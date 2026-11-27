"""MAVSDK-Python wrapper for one PX4 vehicle.

Only real MAVSDK-Python APIs are used: System, core, telemetry, action, offboard, param.
Every MAVSDK call is wrapped in asyncio.wait_for so a dead PX4 can never block the agent.
"""

from __future__ import annotations

import asyncio
import logging
import time
from typing import Any, AsyncIterator, Callable

from .models import Setpoint, VehicleState

log = logging.getLogger(__name__)

CALL_TIMEOUT_S = 5.0
SETPOINT_TIMEOUT_S = 0.5


class VehicleError(RuntimeError):
    pass


class MavsdkVehicle:
    """One PX4 vehicle driven through its own embedded mavsdk_server."""

    def __init__(self, sys_id: int, mavlink_url: str, grpc_port: int,
                 apply_sitl_params: bool = True) -> None:
        self.sys_id = sys_id
        self.mavlink_url = mavlink_url
        self.grpc_port = grpc_port
        self.apply_sitl_params = apply_sitl_params
        self.state = VehicleState()
        self._drone: Any = None
        self._tasks: list[asyncio.Task[None]] = []

    # ------------------------------------------------------------------ connection
    async def connect(self, timeout: float = 60.0) -> None:
        from mavsdk import System  # imported lazily so --mock works without mavsdk installed

        # A separate gRPC port per drone -> one mavsdk_server per agent process.
        self._drone = System(port=self.grpc_port)
        log.info("connecting to %s (mavsdk_server gRPC port %d)", self.mavlink_url, self.grpc_port)
        await self._drone.connect(system_address=self.mavlink_url)

        async def _wait_connected() -> None:
            async for cs in self._drone.core.connection_state():
                if cs.is_connected:
                    return

        await asyncio.wait_for(_wait_connected(), timeout)
        self.state.connected = True
        log.info("PX4 connected")

        for rate_call in (self._drone.telemetry.set_rate_position,
                          self._drone.telemetry.set_rate_velocity_ned):
            try:
                await asyncio.wait_for(rate_call(10.0), CALL_TIMEOUT_S)
            except Exception as exc:  # not fatal; PX4 default rates still work
                log.warning("could not set telemetry rate: %s", exc)

        if self.apply_sitl_params:
            await self._apply_sitl_params()
        self._start_telemetry()

    async def _apply_sitl_params(self) -> None:
        """Failsafe params so offboard flight works in SITL without an RC transmitter/GCS.

        COM_RCL_EXCEPT=4: ignore RC loss while in OFFBOARD. NAV_DLL_ACT=0: no action on GCS loss.
        Do NOT blindly use these on real hardware - review your failsafes there.
        """
        for name, value in (("COM_RCL_EXCEPT", 4), ("NAV_DLL_ACT", 0)):
            try:
                await asyncio.wait_for(self._drone.param.set_param_int(name, value), CALL_TIMEOUT_S)
            except Exception as exc:
                log.warning("could not set %s=%s: %s", name, value, exc)

    def _start_telemetry(self) -> None:
        d = self._drone
        st = self.state

        def on_position(p: Any) -> None:
            st.lat, st.lon = p.latitude_deg, p.longitude_deg
            st.alt_amsl, st.alt_rel = p.absolute_altitude_m, p.relative_altitude_m
            st.last_position_update = time.monotonic()

        def on_velocity(v: Any) -> None:
            st.vn, st.ve, st.vd = v.north_m_s, v.east_m_s, v.down_m_s

        def on_heading(h: Any) -> None:
            st.heading_deg = h.heading_deg

        def on_battery(b: Any) -> None:
            pct = float(b.remaining_percent)
            # MAVSDK < 2 reports 0..1, MAVSDK >= 2 reports 0..100.
            st.battery_pct = pct * 100.0 if pct <= 1.0 else pct

        def on_health(h: Any) -> None:
            st.gps_ok = bool(h.is_global_position_ok)
            st.home_ok = bool(h.is_home_position_ok)

        def on_home(p: Any) -> None:
            st.home_lat, st.home_lon, st.home_alt_amsl = p.latitude_deg, p.longitude_deg, p.absolute_altitude_m

        def on_armed(a: bool) -> None:
            st.armed = bool(a)

        def on_in_air(a: bool) -> None:
            st.in_air = bool(a)

        def on_mode(m: Any) -> None:
            st.flight_mode = getattr(m, "name", str(m))

        def on_conn(cs: Any) -> None:
            st.connected = bool(cs.is_connected)

        streams: list[tuple[str, Callable[[], AsyncIterator[Any]], Callable[[Any], None]]] = [
            ("position", d.telemetry.position, on_position),
            ("velocity", d.telemetry.velocity_ned, on_velocity),
            ("heading", d.telemetry.heading, on_heading),
            ("battery", d.telemetry.battery, on_battery),
            ("health", d.telemetry.health, on_health),
            ("home", d.telemetry.home, on_home),
            ("armed", d.telemetry.armed, on_armed),
            ("in_air", d.telemetry.in_air, on_in_air),
            ("flight_mode", d.telemetry.flight_mode, on_mode),
            ("connection", d.core.connection_state, on_conn),
        ]
        for name, factory, cb in streams:
            self._tasks.append(asyncio.create_task(self._pump(name, factory, cb), name=f"tel-{name}"))

    @staticmethod
    async def _pump(name: str, factory: Callable[[], AsyncIterator[Any]], cb: Callable[[Any], None]) -> None:
        while True:
            try:
                async for item in factory():
                    cb(item)
            except asyncio.CancelledError:
                raise
            except Exception as exc:
                log.warning("telemetry stream %s failed: %s (retrying)", name, exc)
            await asyncio.sleep(1.0)

    # ------------------------------------------------------------------ readiness / takeoff
    async def wait_ready(self, timeout: float = 120.0) -> None:
        """Wait for a global position estimate and a home position."""
        t0 = time.monotonic()
        while not (self.state.gps_ok and self.state.home_ok and self.state.last_position_update):
            if time.monotonic() - t0 > timeout:
                raise VehicleError("timed out waiting for GPS/home position")
            await asyncio.sleep(0.5)
        log.info("vehicle ready (GPS + home ok)")

    async def arm_and_takeoff(self, alt_m: float, timeout: float = 60.0) -> None:
        a = self._drone.action
        await asyncio.wait_for(a.set_takeoff_altitude(alt_m), CALL_TIMEOUT_S)
        await asyncio.wait_for(a.arm(), CALL_TIMEOUT_S)
        await asyncio.wait_for(a.takeoff(), CALL_TIMEOUT_S)
        t0 = time.monotonic()
        while self.state.alt_rel < 0.9 * alt_m:
            if time.monotonic() - t0 > timeout:
                raise VehicleError("takeoff timed out")
            await asyncio.sleep(0.2)
        log.info("takeoff complete (%.1f m)", self.state.alt_rel)

    # ------------------------------------------------------------------ offboard
    async def start_offboard(self) -> None:
        """PX4 requires a setpoint to be streaming BEFORE offboard.start()."""
        from mavsdk.offboard import OffboardError

        st = self.state
        hold = Setpoint(st.lat, st.lon, st.alt_amsl, st.heading_deg)
        for _ in range(5):
            await self.set_setpoint(hold)
            await asyncio.sleep(0.05)
        try:
            await asyncio.wait_for(self._drone.offboard.start(), CALL_TIMEOUT_S)
        except OffboardError as exc:
            raise VehicleError(f"offboard start failed: {exc._result.result}") from exc
        log.info("offboard started")

    async def set_setpoint(self, sp: Setpoint) -> None:
        from mavsdk.offboard import PositionGlobalYaw

        msg = PositionGlobalYaw(sp.lat, sp.lon, sp.alt_amsl, sp.yaw_deg,
                                PositionGlobalYaw.AltitudeType.AMSL)
        await asyncio.wait_for(self._drone.offboard.set_position_global(msg), SETPOINT_TIMEOUT_S)

    async def stop_offboard(self) -> None:
        try:
            await asyncio.wait_for(self._drone.offboard.stop(), CALL_TIMEOUT_S)
        except Exception as exc:
            log.warning("offboard stop failed: %s", exc)

    # ------------------------------------------------------------------ actions
    async def land(self) -> None:
        await asyncio.wait_for(self._drone.action.land(), CALL_TIMEOUT_S)

    async def rtl(self) -> None:
        await asyncio.wait_for(self._drone.action.return_to_launch(), CALL_TIMEOUT_S)

    async def wait_landed(self, timeout: float = 90.0) -> bool:
        t0 = time.monotonic()
        while self.state.in_air:
            if time.monotonic() - t0 > timeout:
                return False
            await asyncio.sleep(0.5)
        return True

    def inject_failure(self) -> None:
        log.warning("inject_failure is only supported by the mock vehicle (kill the PX4 process instead)")

    async def close(self) -> None:
        for t in self._tasks:
            t.cancel()
        await asyncio.gather(*self._tasks, return_exceptions=True)
        self._tasks.clear()
