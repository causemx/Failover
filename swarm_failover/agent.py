"""Swarm agent - one process per drone (simulates that drone's companion computer).

Run:  python -m swarm_failover.agent --id 1 --num 4            (PX4 SITL)
      python -m swarm_failover.agent --id 1 --num 4 --mock     (no PX4 needed)

Concurrent asyncio tasks:
  * telemetry pumps      (inside the vehicle object)
  * swarm comms rx       (datagram callback -> _on_message)
  * heartbeat tx  5 Hz   (health check, HEARTBEAT, LEADER_STATE, status file)
  * election tick 20 Hz
  * control loop  10 Hz  (one loop for every role -> setpoints never stop during a role change)
"""

from __future__ import annotations

import asyncio
import json
import logging
import os
import signal
import time
from pathlib import Path
from typing import Any, Awaitable, TypeVar

from .comms import SwarmComms
from .config import PX4_SITL_HOME, SwarmConfig, parse_args
from .election import Election, Role
from .follower import apply_separation, assign_slot, follower_setpoint
from .health import HealthMonitor
from .leader import MissionRunner, Phase, all_followers_airborne
from .messages import Message, MsgType, parse_priority
from .mock_vehicle import MockVehicle
from .models import PeerState, Setpoint
from .vehicle import MavsdkVehicle

T = TypeVar("T")


class _Stopped(Exception):
    """Raised when shutdown is requested during a pre-flight step."""


class SwarmLog(logging.LoggerAdapter):  # type: ignore[type-arg]
    """Prefixes every line with [t=..][sys=..][role=..][term=..]."""

    def __init__(self, logger: logging.Logger, agent: "Agent") -> None:
        super().__init__(logger, {})
        self.agent = agent

    def process(self, msg: Any, kwargs: Any) -> tuple[Any, Any]:
        a = self.agent
        e = getattr(a, "election", None)
        role = e.role.value if e else "INIT"
        term = e.term if e else 0
        prefix = f"[t={time.monotonic() - a.t0:7.2f}][sys={a.cfg.sys_id}][role={role}][term={term}]"
        return f"{prefix} {msg}", kwargs


class Agent:
    def __init__(self, cfg: SwarmConfig, vehicle: Any) -> None:
        self.t0 = time.monotonic()
        self.cfg = cfg
        self.vehicle = vehicle
        self.log = SwarmLog(logging.getLogger("swarm"), self)

        self.peers: dict[int, PeerState] = {}
        self.leader_state: dict[str, Any] | None = None
        self._leader_state_term = -1

        self.mission = MissionRunner(cfg.mission)
        self.health = HealthMonitor(cfg.health)
        self.comms = SwarmComms(cfg.comms, cfg.sys_id, cfg.num_drones, self._on_message)
        self.election = Election(cfg.sys_id, self._send, cfg.election, now=self._now(),
                                 log=self.log.info, on_role_change=self._on_role_change)

        self.stage = "INIT"  # INIT, CONNECTING, WAIT_READY, TAKEOFF, FLYING, LANDING, LANDED, RETIRED
        self._last_rx_any = self._now()
        self._expect_offboard = False
        self._airborne = False
        self._resume_pending = False
        self._hold_sp: Setpoint | None = None
        self._slot: int | None = None
        self._mission_wait_start = 0.0
        self._link_warned = False
        self._last_warn: dict[str, float] = {}
        self._stop = asyncio.Event()
        self._bg_tasks: list[asyncio.Task[None]] = []

    # ================================================================== utilities
    @staticmethod
    def _now() -> float:
        return time.monotonic()

    def _warn_throttled(self, key: str, msg: str, every_s: float = 2.0) -> None:
        now = self._now()
        if now - self._last_warn.get(key, -1e9) >= every_s:
            self._last_warn[key] = now
            self.log.warning(msg)

    async def _race(self, aw: Awaitable[T]) -> T:
        """Await `aw`, but abort with _Stopped if shutdown is requested first."""
        task = asyncio.ensure_future(aw)
        stop = asyncio.ensure_future(self._stop.wait())
        done, _ = await asyncio.wait({task, stop}, return_when=asyncio.FIRST_COMPLETED)
        if task in done:
            stop.cancel()
            return task.result()
        task.cancel()
        await asyncio.gather(task, return_exceptions=True)
        raise _Stopped()

    def _fresh_peers(self, now: float) -> list[PeerState]:
        return [p for p in self.peers.values() if now - p.last_seen < self.cfg.peer_fresh_s]

    # ================================================================== messaging
    def _send(self, mtype: MsgType, payload: dict[str, Any], term: int) -> None:
        self.comms.send(mtype, payload, term)

    def _on_message(self, msg: Message) -> None:
        now = self._now()
        self._last_rx_any = now
        if self._link_warned:
            self.log.info("swarm link restored")
            self._link_warned = False
        p = msg.payload
        if msg.type is MsgType.HEARTBEAT:
            peer = self.peers.setdefault(msg.sender_id, PeerState(sys_id=msg.sender_id))
            try:
                peer.role = str(p.get("role", "FOLLOWER"))
                peer.term = msg.term
                peer.health_ok = bool(p.get("health_ok", False))
                peer.priority = parse_priority(p.get("priority")) or (0, 0, -msg.sender_id)
                peer.lat, peer.lon = float(p["lat"]), float(p["lon"])
                peer.alt_amsl = float(p["alt_abs"])
                peer.heading_deg = float(p.get("yaw", 0.0))
                peer.vn, peer.ve, peer.vd = (float(p.get(k, 0.0)) for k in ("vn", "ve", "vd"))
                peer.in_air = bool(p.get("in_air", False))
                peer.battery_pct = float(p.get("battery_pct", 0.0))
                peer.last_seen = now
            except (KeyError, TypeError, ValueError):
                self._warn_throttled(f"badhb{msg.sender_id}", f"malformed heartbeat from {msg.sender_id}")
                return
        elif msg.type is MsgType.LEADER_STATE and msg.term >= self._leader_state_term:
            self._leader_state_term = msg.term
            self.leader_state = dict(p, _sender=msg.sender_id, _term=msg.term)
        self.election.handle(msg, now)

    def _on_role_change(self, old: Role, new: Role) -> None:
        self._hold_sp = None
        if new is Role.LEADER:
            self._resume_pending = True
            self.log.warning("*** I AM THE LEADER ***")

    # ================================================================== background loops
    async def _heartbeat_loop(self) -> None:
        period = 1.0 / self.cfg.heartbeat_hz
        while True:
            now = self._now()
            st = self.vehicle.state
            was_ok = self.health.healthy
            if self.cfg.observe:
                ok = True  # ground test: local health checks are ignored, always eligible to lead
            else:
                ok = self.health.evaluate(st, now, self._expect_offboard, latch=self._airborne)
            if was_ok and not ok:
                self.log.warning(f"UNHEALTHY: {', '.join(self.health.reasons)}")
            self.election.update_self(ok, st.battery_pct, now)

            e = self.election
            self._send(MsgType.HEARTBEAT, {
                "role": e.role.value, "health_ok": ok, "priority": list(e.priority),
                "leader_id": e.leader_id,
                "lat": st.lat, "lon": st.lon, "alt_abs": st.alt_amsl,
                "vn": st.vn, "ve": st.ve, "vd": st.vd, "yaw": st.heading_deg,
                "battery_pct": round(st.battery_pct, 1), "in_air": st.in_air,
            }, e.term)
            if e.is_leader:
                self._send(MsgType.LEADER_STATE, self.mission.state_payload(), e.term)
            self._write_status(ok)
            await asyncio.sleep(period)

    async def _election_loop(self) -> None:
        period = 1.0 / self.cfg.election_tick_hz
        while True:
            self.election.tick(self._now())
            await asyncio.sleep(period)

    def _write_status(self, ok: bool) -> None:
        """Small JSON file per drone for scripts/monitor.py and scripts/kill_leader.py."""
        st = self.vehicle.state
        e = self.election
        data = {
            "sys_id": self.cfg.sys_id, "pid": os.getpid(), "wall_time": time.time(),
            "role": e.role.value, "term": e.term, "leader_id": e.leader_id,
            "health_ok": ok, "reasons": self.health.reasons, "stage": self.stage,
            "lat": st.lat, "lon": st.lon, "alt_rel": round(st.alt_rel, 2), "in_air": st.in_air,
            "battery_pct": round(st.battery_pct, 1), "flight_mode": st.flight_mode,
            "slot": self._slot,
            "mission_index": self.mission.index if e.is_leader else (self.leader_state or {}).get("mission_index"),
            "mission_phase": self.mission.phase.value if e.is_leader else (self.leader_state or {}).get("mission_phase"),
        }
        try:
            d = Path(self.cfg.status_dir)
            d.mkdir(parents=True, exist_ok=True)
            tmp = d / f".{self.cfg.sys_id}.json.tmp"
            tmp.write_text(json.dumps(data))
            os.replace(tmp, d / f"{self.cfg.sys_id}.json")
        except OSError:
            pass

    # ================================================================== control
    def _hold(self) -> Setpoint:
        if self._hold_sp is None:
            st = self.vehicle.state
            self._hold_sp = Setpoint(st.lat, st.lon, st.alt_amsl, st.heading_deg)
        return self._hold_sp

    def _compute_setpoint(self, now: float) -> tuple[Setpoint | None, str | None]:
        """Decide this cycle's setpoint. Returns (setpoint, outcome) - outcome ends the loop."""
        st = self.vehicle.state
        if self.health.latched:
            return None, "retire"

        silent = now - self._last_rx_any
        if self.cfg.num_drones > 1:
            if silent > self.cfg.link_loss_rtl_s:
                return None, "link_lost"
            if silent > self.cfg.link_loss_hover_s:
                if not self._link_warned:
                    self.log.warning(f"swarm link lost for {silent:.1f}s -> hovering")
                    self._link_warned = True
                return self._hold(), None

        e = self.election
        fresh = self._fresh_peers(now)
        sp: Setpoint | None = None

        if e.role is Role.LEADER:
            if self._resume_pending:
                self._resume_pending = False
                ls = self.leader_state
                if ls and ls.get("_sender") != self.cfg.sys_id:
                    self.mission.resume_from(int(ls.get("mission_index", 0)), str(ls.get("mission_phase", "")))
                self.log.info(f"leading mission from waypoint {self.mission.index} ({self.mission.phase.value})")
            if self.mission.phase is Phase.WAITING:
                airborne = [p.in_air for p in fresh if p.health_ok]
                waited = now - self._mission_wait_start
                ready = all_followers_airborne(airborne) and waited > 2.0
                alone = not airborne and waited > 5.0
                if ready or alone or waited > self.cfg.mission.wait_followers_timeout_s:
                    self.mission.start()
                    self.log.info(f"mission started ({len(airborne)} followers airborne)")
            sp = self.mission.setpoint(st)
            if self.mission.phase is Phase.DONE:
                self.log.info("mission complete")
                return None, "mission_done"
            if sp is not None:
                self._hold_sp = None

        elif e.role is Role.FOLLOWER and e.leader_id is not None:
            leader = self.peers.get(e.leader_id)
            ls = self.leader_state
            if ls and ls.get("_sender") == e.leader_id and ls.get("mission_phase") == Phase.DONE.value:
                self.log.info("leader reports mission DONE")
                return None, "mission_done"
            if leader and now - leader.last_seen < self.cfg.election.leader_timeout:
                follower_ids = [p.sys_id for p in fresh
                                if p.health_ok and p.sys_id != e.leader_id and p.role != Role.LEADER.value]
                slot = min(assign_slot(self.cfg.sys_id, follower_ids), len(self.cfg.formation.slots) - 1)
                if slot != self._slot:
                    self.log.info(f"formation slot -> {slot} behind leader {e.leader_id}")
                    self._slot = slot
                sp = follower_setpoint(leader, self.cfg.formation.slots[slot])
                self._hold_sp = None

        if sp is None:
            sp = self._hold()  # candidate / no leader yet / waiting: hover in place

        neighbours = [p for p in fresh if p.in_air]
        sp, too_close = apply_separation(st.lat, st.lon, st.alt_amsl, sp, neighbours,
                                         self.cfg.min_separation_m, self.cfg.separation_push_m)
        if too_close is not None:
            self._warn_throttled("sep", f"separation < {self.cfg.min_separation_m} m to drone {too_close}: evading")
        return sp, None

    async def _control_loop(self) -> str:
        period = 1.0 / self.cfg.control_hz
        self._mission_wait_start = self._now()
        while not self._stop.is_set():
            t = self._now()
            sp, outcome = self._compute_setpoint(t)
            if outcome:
                return outcome
            assert sp is not None
            try:
                await self.vehicle.set_setpoint(sp)
            except Exception as exc:  # health monitor decides if this is fatal
                self._warn_throttled("sp", f"setpoint failed: {exc!r}")
            await asyncio.sleep(max(0.0, period - (self._now() - t)))
        return "stopped"

    # ================================================================== lifecycle
    async def run(self) -> None:
        loop = asyncio.get_running_loop()
        for sig in (signal.SIGINT, signal.SIGTERM):
            loop.add_signal_handler(sig, self._request_stop)
        if hasattr(signal, "SIGUSR1"):
            loop.add_signal_handler(signal.SIGUSR1, self.vehicle.inject_failure)

        await self.comms.start()
        self._bg_tasks = [asyncio.create_task(self._heartbeat_loop(), name="heartbeat"),
                          asyncio.create_task(self._election_loop(), name="election")]
        try:
            self.stage = "CONNECTING"
            await self._race(self.vehicle.connect())
            if self.cfg.observe:
                # Ground test: heartbeats + election only. Never arms, never sends setpoints.
                self.stage = "OBSERVE"
                self.log.warning("OBSERVE mode: no arm/takeoff, health checks ignored. Ctrl+C to quit")
                await self._stop.wait()
                return
            self.stage = "WAIT_READY"
            await self._race(self.vehicle.wait_ready())
            self.stage = "TAKEOFF"
            self.log.info(f"arming and taking off to {self.cfg.takeoff_alt_m} m")
            await self._race(self.vehicle.arm_and_takeoff(self.cfg.takeoff_alt_m))
            self._airborne = True
            await self._race(self.vehicle.start_offboard())
            self._expect_offboard = True
            self.stage = "FLYING"
            outcome = await self._control_loop()
            self.log.info(f"control loop finished: {outcome}")
            await self._finish(outcome)
        except _Stopped:
            self.log.info("stopped before flight")
            if self._airborne:
                await self._finish("stopped")
        except Exception:
            self.log.exception("fatal error")
            if self._airborne:
                await self._finish("error")
        finally:
            for t in self._bg_tasks:
                t.cancel()
            await asyncio.gather(*self._bg_tasks, return_exceptions=True)
            self.comms.close()
            await self.vehicle.close()
            self.log.info("agent exited")

    def _request_stop(self) -> None:
        self.log.info("shutdown requested")
        self._stop.set()

    async def _finish(self, outcome: str) -> None:
        """Leave the swarm safely: land (normal), RTL (fault / link loss) or just retire."""
        self._expect_offboard = False
        if outcome in ("retire", "link_lost"):
            self.stage = "RETIRED"
            self.log.warning(f"{outcome}: leaving swarm, RTL")
            try:
                await self.vehicle.stop_offboard()
                await self.vehicle.rtl()
            except Exception as exc:
                self.log.error(f"RTL command failed ({exc!r}) - vehicle unreachable; PX4 failsafe applies")
                # Keep heartbeating as unhealthy so the swarm knows, until Ctrl+C.
                await self._stop.wait()
                return
        else:
            self.stage = "LANDING"
            try:
                await self.vehicle.stop_offboard()
                await self.vehicle.land()
            except Exception as exc:
                self.log.error(f"land command failed: {exc!r}")
                return
        landed = await self.vehicle.wait_landed()
        self.stage = "LANDED" if landed else self.stage
        self.log.info("landed" if landed else "landing not confirmed")
        await asyncio.sleep(1.0)  # let the last heartbeats / DONE state go out


def make_vehicle(cfg: SwarmConfig) -> Any:
    if cfg.mock:
        return MockVehicle(cfg.sys_id, *PX4_SITL_HOME)
    # Observe mode never writes params to the flight controller.
    return MavsdkVehicle(cfg.sys_id, cfg.mavlink_url, cfg.grpc_port,
                         cfg.apply_sitl_params and not cfg.observe)


def main(argv: list[str] | None = None) -> None:
    cfg = parse_args(argv)
    logging.basicConfig(level=getattr(logging, cfg.log_level.upper(), logging.INFO),
                        format="%(asctime)s %(levelname)-7s %(message)s")
    asyncio.run(Agent(cfg, make_vehicle(cfg)).run())


if __name__ == "__main__":
    main()
