"""Configuration dataclasses + command-line parsing.

Every timeout, port and offset lives here and can be overridden from the CLI.
"""

from __future__ import annotations

import argparse
import json
from dataclasses import dataclass, field
from pathlib import Path

from .election import ElectionConfig
from .geo import offset_latlon

# PX4 SITL default home (Zurich) - used for the default mission and the mock vehicles.
PX4_SITL_HOME = (47.397742, 8.545594, 488.0)


@dataclass(frozen=True)
class Waypoint:
    lat: float
    lon: float
    rel_alt: float  # metres above the leader's home position


@dataclass
class CommsConfig:
    """Swarm network (drone-to-drone), separate from MAVLink.

    unicast:   each agent listens on base_port + sys_id at unicast_host (SITL / one machine).
    multicast: everyone joins multicast_group:base_port (real companion computers on WiFi/mesh).
    """

    mode: str = "unicast"
    unicast_host: str = "127.0.0.1"
    base_port: int = 5600
    multicast_group: str = "239.255.0.1"
    interface_ip: str = "0.0.0.0"


@dataclass
class HealthConfig:
    min_battery_pct: float = 20.0
    telemetry_stale_s: float = 1.0   # no position update for this long -> PX4 link is dead
    debounce_s: float = 0.5          # a fault must persist this long before we act on it
    offboard_lost_s: float = 1.0     # PX4 left OFFBOARD on its own (failsafe) for this long


@dataclass
class FormationConfig:
    # Body-frame offsets relative to the leader: (forward, right, up) metres. Slot k -> k-th follower.
    slots: list[tuple[float, float, float]] = field(default_factory=lambda: [
        (-6.0, -6.0, 0.0), (-6.0, 6.0, 0.0),
        (-12.0, -12.0, 0.0), (-12.0, 12.0, 0.0),
        (-18.0, -18.0, 0.0), (-18.0, 18.0, 0.0),
    ])


@dataclass
class MissionConfig:
    waypoints: list[Waypoint] = field(default_factory=list)
    acceptance_radius_m: float = 2.0
    acceptance_alt_m: float = 1.5
    carrot_dist_m: float = 6.0          # leader chases a point this far ahead -> moderate speed
    wait_followers_timeout_s: float = 30.0


@dataclass
class SwarmConfig:
    sys_id: int = 1
    num_drones: int = 4

    mavlink_base_port: int = 14540
    grpc_base_port: int = 50051
    mavlink_url_template: str = "udpin://0.0.0.0:{port}"  # MAVSDK >= 2; older: "udp://:{port}"
    apply_sitl_params: bool = True

    takeoff_alt_m: float = 10.0
    heartbeat_hz: float = 5.0
    control_hz: float = 10.0
    election_tick_hz: float = 20.0

    min_separation_m: float = 3.0
    separation_push_m: float = 3.0
    peer_fresh_s: float = 2.0

    link_loss_hover_s: float = 5.0
    link_loss_rtl_s: float = 15.0

    status_dir: str = "/tmp/swarm_status"
    mock: bool = False
    observe: bool = False  # ground test: connect + election only, no arm/takeoff, health checks ignored
    log_level: str = "INFO"

    comms: CommsConfig = field(default_factory=CommsConfig)
    health: HealthConfig = field(default_factory=HealthConfig)
    election: ElectionConfig = field(default_factory=ElectionConfig)
    formation: FormationConfig = field(default_factory=FormationConfig)
    mission: MissionConfig = field(default_factory=MissionConfig)

    @property
    def mavlink_port(self) -> int:
        """PX4 SITL instance i (sys_id = i+1) exposes offboard MAVLink on 14540 + i."""
        return self.mavlink_base_port + self.sys_id - 1

    @property
    def grpc_port(self) -> int:
        """Each agent runs its own mavsdk_server, so gRPC ports must not collide."""
        return self.grpc_base_port + self.sys_id - 1

    @property
    def mavlink_url(self) -> str:
        return self.mavlink_url_template.format(port=self.mavlink_port)


def default_mission(home_lat: float = PX4_SITL_HOME[0], home_lon: float = PX4_SITL_HOME[1],
                    alt: float = 15.0) -> list[Waypoint]:
    """A 50 m square starting north of home, ending back over home."""
    pts = [(50.0, 0.0), (50.0, 50.0), (0.0, 50.0), (0.0, 0.0)]
    out = []
    for dn, de in pts:
        lat, lon = offset_latlon(home_lat, home_lon, dn, de)
        out.append(Waypoint(lat, lon, alt))
    return out


def load_mission(path: str) -> list[Waypoint]:
    """Load waypoints from JSON: [{"lat": .., "lon": .., "rel_alt": ..}, ...]."""
    data = json.loads(Path(path).read_text())
    return [Waypoint(float(w["lat"]), float(w["lon"]), float(w["rel_alt"])) for w in data]


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Swarm failover agent (one per drone).")
    p.add_argument("--id", type=int, required=True, help="MAV_SYS_ID of this drone (1..N)")
    p.add_argument("--num", type=int, default=4, help="number of drones in the swarm")
    p.add_argument("--mock", action="store_true", help="use a simulated kinematic vehicle (no PX4)")
    p.add_argument("--observe", action="store_true",
                   help="ground test: connect and run the election only; never arm/take off; "
                        "ignore local health checks (always healthy); do not write params")
    p.add_argument("--mission-file", help="JSON waypoint file (default: 50 m square at SITL home)")
    p.add_argument("--takeoff-alt", type=float, default=10.0)
    p.add_argument("--mavlink-base-port", type=int, default=14540)
    p.add_argument("--grpc-base-port", type=int, default=50051)
    p.add_argument("--mavlink-url-template", default="udpin://0.0.0.0:{port}",
                   help='use "udp://:{port}" for MAVSDK < 2')
    p.add_argument("--no-sitl-params", action="store_true",
                   help="do not set SITL-friendly failsafe params on connect")
    p.add_argument("--comms-mode", choices=["unicast", "multicast"], default="unicast")
    p.add_argument("--comms-host", default="127.0.0.1")
    p.add_argument("--comms-port", type=int, default=5600)
    p.add_argument("--multicast-group", default="239.255.0.1")
    p.add_argument("--interface-ip", default="0.0.0.0")
    p.add_argument("--leader-timeout", type=float, default=1.5)
    p.add_argument("--election-timeout", type=float, default=0.5)
    p.add_argument("--coordinator-timeout", type=float, default=1.5)
    p.add_argument("--min-battery", type=float, default=20.0)
    p.add_argument("--min-separation", type=float, default=3.0)
    p.add_argument("--link-loss-hover", type=float, default=5.0)
    p.add_argument("--link-loss-rtl", type=float, default=15.0)
    p.add_argument("--status-dir", default="/tmp/swarm_status")
    p.add_argument("--log-level", default="INFO")
    return p


def parse_args(argv: list[str] | None = None) -> SwarmConfig:
    """Build a SwarmConfig from command-line arguments."""
    a = build_arg_parser().parse_args(argv)
    if not 1 <= a.id <= a.num:
        raise SystemExit(f"--id must be in 1..{a.num}")
    cfg = SwarmConfig(
        sys_id=a.id,
        num_drones=a.num,
        mock=a.mock,
        observe=a.observe,
        takeoff_alt_m=a.takeoff_alt,
        mavlink_base_port=a.mavlink_base_port,
        grpc_base_port=a.grpc_base_port,
        mavlink_url_template=a.mavlink_url_template,
        apply_sitl_params=not a.no_sitl_params,
        min_separation_m=a.min_separation,
        link_loss_hover_s=a.link_loss_hover,
        link_loss_rtl_s=a.link_loss_rtl,
        status_dir=a.status_dir,
        log_level=a.log_level,
        comms=CommsConfig(mode=a.comms_mode, unicast_host=a.comms_host, base_port=a.comms_port,
                          multicast_group=a.multicast_group, interface_ip=a.interface_ip),
        health=HealthConfig(min_battery_pct=a.min_battery),
        election=ElectionConfig(leader_timeout=a.leader_timeout,
                                election_timeout=a.election_timeout,
                                coordinator_timeout=a.coordinator_timeout),
    )
    cfg.mission.waypoints = load_mission(a.mission_file) if a.mission_file else default_mission()
    if a.num - 1 > len(cfg.formation.slots):
        raise SystemExit(f"only {len(cfg.formation.slots)} formation slots defined")
    return cfg
