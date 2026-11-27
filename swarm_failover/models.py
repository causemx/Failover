"""Plain data containers shared across modules (no MAVSDK dependency)."""

from __future__ import annotations

from dataclasses import dataclass, field


@dataclass
class VehicleState:
    """Latest known state of the local vehicle, updated by telemetry tasks."""

    connected: bool = False
    lat: float = 0.0
    lon: float = 0.0
    alt_amsl: float = 0.0
    alt_rel: float = 0.0
    vn: float = 0.0
    ve: float = 0.0
    vd: float = 0.0
    heading_deg: float = 0.0
    battery_pct: float = 100.0
    armed: bool = False
    in_air: bool = False
    gps_ok: bool = False
    home_ok: bool = False
    home_lat: float = 0.0
    home_lon: float = 0.0
    home_alt_amsl: float = 0.0
    flight_mode: str = "UNKNOWN"
    last_position_update: float = 0.0  # time.monotonic() of the last position sample


@dataclass(frozen=True)
class Setpoint:
    """Global position setpoint. Altitude is AMSL so every vehicle shares the same reference."""

    lat: float
    lon: float
    alt_amsl: float
    yaw_deg: float


@dataclass
class PeerState:
    """What we know about another swarm member, built from its HEARTBEAT messages."""

    sys_id: int
    role: str = "FOLLOWER"
    term: int = 0
    health_ok: bool = False
    priority: tuple[int, int, int] = (0, 0, 0)
    lat: float = 0.0
    lon: float = 0.0
    alt_amsl: float = 0.0
    heading_deg: float = 0.0
    vn: float = 0.0
    ve: float = 0.0
    vd: float = 0.0
    in_air: bool = False
    battery_pct: float = 0.0
    last_seen: float = field(default=0.0)
