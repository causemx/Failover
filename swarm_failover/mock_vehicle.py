"""Kinematic stand-in for a PX4 vehicle, same interface as MavsdkVehicle.

Lets you run and debug the full swarm (comms, election, formation, failover) on any
machine without PX4/Gazebo: `python -m swarm_failover.agent --id 1 --num 4 --mock`.
Send SIGUSR1 to an agent to simulate its PX4 crashing (telemetry freezes).
"""

from __future__ import annotations

import asyncio
import logging
import math
import time

from .geo import ne_offset, offset_latlon
from .models import Setpoint, VehicleState

log = logging.getLogger(__name__)


class MockVehicle:
    def __init__(self, sys_id: int, home_lat: float, home_lon: float, home_alt_amsl: float,
                 spawn_spacing_m: float = 5.0, max_h_speed: float = 6.0, max_v_speed: float = 2.5,
                 battery_drain_pct_s: float = 0.05, sim_hz: float = 20.0) -> None:
        self.sys_id = sys_id
        lat, lon = offset_latlon(home_lat, home_lon, 0.0, spawn_spacing_m * (sys_id - 1))
        self.state = VehicleState(home_lat=lat, home_lon=lon, home_alt_amsl=home_alt_amsl,
                                  lat=lat, lon=lon, alt_amsl=home_alt_amsl)
        self.max_h = max_h_speed
        self.max_v = max_v_speed
        self.drain = battery_drain_pct_s
        self.dt = 1.0 / sim_hz
        self._mode = "IDLE"
        self._sp: Setpoint | None = None
        self._takeoff_alt = 10.0
        self._crashed = False
        self._task: asyncio.Task[None] | None = None

    async def connect(self, timeout: float = 60.0) -> None:
        await asyncio.sleep(0.2)
        self.state.connected = True
        self.state.flight_mode = "HOLD"
        self._task = asyncio.create_task(self._sim(), name="mock-sim")
        log.info("mock vehicle connected")

    async def _sim(self) -> None:
        t_start = time.monotonic()
        while True:
            await asyncio.sleep(self.dt)
            if self._crashed:
                continue  # frozen: no more telemetry updates
            st = self.state
            st.gps_ok = st.home_ok = time.monotonic() - t_start > 1.0
            if st.armed:
                st.battery_pct = max(0.0, st.battery_pct - self.drain * self.dt)
            target: tuple[float, float, float] | None = None
            if self._mode == "TAKEOFF":
                target = (st.lat, st.lon, st.home_alt_amsl + self._takeoff_alt)
                if abs(st.alt_amsl - target[2]) < 0.2:
                    self._mode = "HOLD"
            elif self._mode == "OFFBOARD" and self._sp is not None:
                target = (self._sp.lat, self._sp.lon, self._sp.alt_amsl)
                st.heading_deg = self._sp.yaw_deg
            elif self._mode == "RTL":
                rtl_alt = st.home_alt_amsl + max(15.0, st.alt_rel)
                if math.hypot(*ne_offset(st.lat, st.lon, st.home_lat, st.home_lon)) < 0.5:
                    self._mode = "LAND"
                else:
                    target = (st.home_lat, st.home_lon, rtl_alt)
            if self._mode == "LAND":
                target = (st.lat, st.lon, st.home_alt_amsl)
            if target:
                self._move_toward(*target)
            if self._mode == "LAND" and st.alt_amsl - st.home_alt_amsl < 0.1:
                st.in_air = False
                st.armed = False
                self._mode = "IDLE"
            st.alt_rel = st.alt_amsl - st.home_alt_amsl
            st.flight_mode = {"IDLE": "HOLD", "RTL": "RETURN_TO_LAUNCH"}.get(self._mode, self._mode)
            st.last_position_update = time.monotonic()

    def _move_toward(self, lat: float, lon: float, alt: float) -> None:
        st = self.state
        dn, de = ne_offset(st.lat, st.lon, lat, lon)
        dist = math.hypot(dn, de)
        # P-controller with speed saturation, roughly like PX4's position controller
        speed = min(self.max_h, 0.8 * dist)
        if dist > 1e-3:
            vn, ve = dn / dist * speed, de / dist * speed
        else:
            vn = ve = 0.0
        dz = alt - st.alt_amsl
        vz = max(-self.max_v, min(self.max_v, 1.0 * dz))
        st.lat, st.lon = offset_latlon(st.lat, st.lon, vn * self.dt, ve * self.dt)
        st.alt_amsl += vz * self.dt
        st.vn, st.ve, st.vd = vn, ve, -vz
        if st.alt_amsl - st.home_alt_amsl > 0.3:
            st.in_air = True

    def _check(self) -> None:
        if self._crashed or not self.state.connected:
            raise ConnectionError("vehicle not connected")

    async def wait_ready(self, timeout: float = 120.0) -> None:
        while not (self.state.gps_ok and self.state.home_ok):
            await asyncio.sleep(0.2)

    async def arm_and_takeoff(self, alt_m: float, timeout: float = 60.0) -> None:
        self._check()
        self.state.armed = True
        self._takeoff_alt = alt_m
        self._mode = "TAKEOFF"
        while self.state.alt_rel < 0.9 * alt_m:
            self._check()
            await asyncio.sleep(0.1)

    async def start_offboard(self) -> None:
        self._check()
        st = self.state
        self._sp = Setpoint(st.lat, st.lon, st.alt_amsl, st.heading_deg)
        self._mode = "OFFBOARD"

    async def set_setpoint(self, sp: Setpoint) -> None:
        self._check()
        self._sp = sp

    async def stop_offboard(self) -> None:
        if self._mode == "OFFBOARD":
            self._mode = "HOLD"

    async def land(self) -> None:
        self._check()
        self._mode = "LAND"

    async def rtl(self) -> None:
        self._check()
        self._mode = "RTL"

    async def wait_landed(self, timeout: float = 90.0) -> bool:
        t0 = time.monotonic()
        while self.state.in_air:
            if self._crashed or time.monotonic() - t0 > timeout:
                return False
            await asyncio.sleep(0.2)
        return True

    def inject_failure(self) -> None:
        """Simulate PX4 dying: telemetry freezes, commands fail."""
        log.warning("MOCK: injecting vehicle failure (PX4 crash)")
        self._crashed = True

    async def close(self) -> None:
        if self._task:
            self._task.cancel()
            await asyncio.gather(self._task, return_exceptions=True)
