"""Leader behaviour: fly the mission and publish progress so a successor can resume it."""

from __future__ import annotations

from enum import Enum
from typing import Any

from .config import MissionConfig, Waypoint
from .geo import bearing_deg, distance_m, ne_offset, offset_latlon
from .models import Setpoint, VehicleState


class Phase(str, Enum):
    WAITING = "WAITING"   # airborne, waiting for followers to take off
    MISSION = "MISSION"
    DONE = "DONE"         # last waypoint reached -> everybody lands


class MissionRunner:
    """Tracks mission progress. The new leader resumes from the cached index after a failover."""

    def __init__(self, cfg: MissionConfig) -> None:
        self.cfg = cfg
        self.waypoints: list[Waypoint] = list(cfg.waypoints)
        self.index = 0
        self.phase = Phase.WAITING

    def resume_from(self, index: int, phase: str) -> None:
        """Adopt the last progress published by the previous leader (never go backwards)."""
        try:
            p = Phase(phase)
        except ValueError:
            p = Phase.WAITING
        index = max(0, min(index, len(self.waypoints)))
        if index > self.index or (index == self.index and _rank(p) > _rank(self.phase)):
            self.index = index
            self.phase = p
        if self.index >= len(self.waypoints):
            self.phase = Phase.DONE

    def start(self) -> None:
        if self.phase is Phase.WAITING:
            self.phase = Phase.MISSION

    def current(self) -> Waypoint | None:
        return self.waypoints[self.index] if self.index < len(self.waypoints) else None

    def setpoint(self, st: VehicleState) -> Setpoint | None:
        """Next carrot setpoint toward the current waypoint; advances when it is reached.

        Returns None when there is nothing to fly to (WAITING or DONE) - caller holds.
        """
        if self.phase is not Phase.MISSION:
            return None
        wp = self.current()
        while wp is not None:
            target_alt = st.home_alt_amsl + wp.rel_alt
            horiz = distance_m(st.lat, st.lon, wp.lat, wp.lon)
            if horiz <= self.cfg.acceptance_radius_m and abs(st.alt_amsl - target_alt) <= self.cfg.acceptance_alt_m:
                self.index += 1
                wp = self.current()
                continue
            yaw = bearing_deg(st.lat, st.lon, wp.lat, wp.lon) if horiz > 1.0 else st.heading_deg
            if horiz > self.cfg.carrot_dist_m:
                dn, de = ne_offset(st.lat, st.lon, wp.lat, wp.lon)
                k = self.cfg.carrot_dist_m / horiz
                lat, lon = offset_latlon(st.lat, st.lon, dn * k, de * k)
            else:
                lat, lon = wp.lat, wp.lon
            return Setpoint(lat, lon, target_alt, yaw)
        self.phase = Phase.DONE
        return None

    def state_payload(self) -> dict[str, Any]:
        wp = self.current()
        return {
            "mission_index": self.index,
            "mission_phase": self.phase.value,
            "target_lat": wp.lat if wp else None,
            "target_lon": wp.lon if wp else None,
            "target_rel_alt": wp.rel_alt if wp else None,
        }


def _rank(p: Phase) -> int:
    return {Phase.WAITING: 0, Phase.MISSION: 1, Phase.DONE: 2}[p]


def all_followers_airborne(peer_in_air: list[bool]) -> bool:
    """True once every live, healthy follower reports in-air (and there is at least one)."""
    return bool(peer_in_air) and all(peer_in_air)
