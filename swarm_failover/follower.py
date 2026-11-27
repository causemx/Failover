"""Follower behaviour: hold a formation slot relative to the leader, plus collision avoidance.

Slot policy: followers SHIFT slots. After every leadership change the live, healthy
non-leader drones are sorted by sys_id and take slots 0, 1, 2, ... in order. This keeps
the formation compact (no hole where the new leader used to fly) and every follower can
compute the same assignment locally from heartbeats, with no extra messages.
"""

from __future__ import annotations

import math
from typing import Iterable

from .geo import body_to_ne, distance_3d_m, ne_offset, offset_latlon
from .models import PeerState, Setpoint


def assign_slot(my_id: int, follower_ids: Iterable[int]) -> int:
    """Index of my slot among the current followers (sorted by sys_id)."""
    ids = sorted(set(follower_ids) | {my_id})
    return ids.index(my_id)


def follower_setpoint(leader: PeerState, slot_offset: tuple[float, float, float]) -> Setpoint:
    """Leader position + slot offset rotated by the leader's heading. Yaw matches the leader."""
    fwd, right, up = slot_offset
    dn, de = body_to_ne(fwd, right, leader.heading_deg)
    lat, lon = offset_latlon(leader.lat, leader.lon, dn, de)
    return Setpoint(lat, lon, leader.alt_amsl + up, leader.heading_deg)


def apply_separation(my_lat: float, my_lon: float, my_alt: float, target: Setpoint,
                     peers: Iterable[PeerState], min_sep_m: float,
                     push_m: float) -> tuple[Setpoint, int | None]:
    """If any peer is closer than min_sep_m, replace the target with a point pushed away
    from the closest one (keeps the target altitude). Returns (setpoint, offending_peer_id)."""
    closest: PeerState | None = None
    closest_d = math.inf
    for p in peers:
        d = distance_3d_m(my_lat, my_lon, my_alt, p.lat, p.lon, p.alt_amsl)
        if d < closest_d:
            closest, closest_d = p, d
    if closest is None or closest_d >= min_sep_m:
        return target, None
    dn, de = ne_offset(closest.lat, closest.lon, my_lat, my_lon)  # from peer to me
    norm = math.hypot(dn, de)
    if norm < 0.1:  # directly above/below: deterministic sideways push based on sys_id order
        dn, de, norm = 0.0, 1.0, 1.0
    lat, lon = offset_latlon(my_lat, my_lon, dn / norm * push_m, de / norm * push_m)
    return Setpoint(lat, lon, target.alt_amsl, target.yaw_deg), closest.sys_id
