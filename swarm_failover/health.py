"""Local self-health monitor.

A drone is unhealthy if any of these persists longer than `debounce_s`:
  * disconnected       - MAVSDK reports the PX4 link is down
  * telemetry_stale    - no position update for telemetry_stale_s (PX4 crashed / link dead;
                         detected much faster than MAVSDK's own connection timeout)
  * no_gps             - no valid global position
  * battery_low        - below min_battery_pct
  * disarmed_in_air    - PX4 says in-air but disarmed
  * offboard_lost      - we expect OFFBOARD but PX4 switched mode on its own (failsafe)

Once airborne, unhealthiness is latched: the drone RTLs and retires from the swarm.
"""

from __future__ import annotations

from .config import HealthConfig
from .models import VehicleState


class HealthMonitor:
    def __init__(self, cfg: HealthConfig) -> None:
        self.cfg = cfg
        self._bad_since: float | None = None
        self._offboard_lost_since: float | None = None
        self._latched = False
        self.healthy = False
        self.reasons: list[str] = []

    def evaluate(self, st: VehicleState, now: float, expect_offboard: bool, latch: bool,
                 ignore_gps: bool = False) -> bool:
        """Update and return the debounced health flag.

        ignore_gps: skip the no_gps check (ground testing with --observe only).
        """
        if self._latched:
            return False
        reasons: list[str] = []
        if not st.connected:
            reasons.append("disconnected")
        if st.last_position_update and now - st.last_position_update > self.cfg.telemetry_stale_s:
            reasons.append("telemetry_stale")
        if not st.gps_ok and not ignore_gps:
            reasons.append("no_gps")
        if st.battery_pct < self.cfg.min_battery_pct:
            reasons.append("battery_low")
        if st.in_air and not st.armed:
            reasons.append("disarmed_in_air")
        if expect_offboard and st.flight_mode != "OFFBOARD":
            if self._offboard_lost_since is None:
                self._offboard_lost_since = now
            if now - self._offboard_lost_since >= self.cfg.offboard_lost_s:
                reasons.append(f"offboard_lost(mode={st.flight_mode})")
        else:
            self._offboard_lost_since = None

        if reasons:
            if self._bad_since is None:
                self._bad_since = now
            if now - self._bad_since >= self.cfg.debounce_s:
                self.healthy = False
                self.reasons = reasons
                if latch:
                    self._latched = True
                return False
            return self.healthy  # still inside the debounce window
        self._bad_since = None
        self.reasons = []
        self.healthy = True
        return True

    @property
    def latched(self) -> bool:
        return self._latched
