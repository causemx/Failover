"""Geodesy helpers.

Every PX4 instance has its own local NED origin, so formation maths is done on
GPS coordinates: a local flat-earth (equirectangular) approximation around the
points involved. Accurate to well under 0.1 % over a few km, plenty for a swarm.
"""

from __future__ import annotations

import math

EARTH_RADIUS_M = 6_378_137.0


def offset_latlon(lat: float, lon: float, d_north: float, d_east: float) -> tuple[float, float]:
    """Return the point d_north / d_east metres away from (lat, lon)."""
    dlat = d_north / EARTH_RADIUS_M
    dlon = d_east / (EARTH_RADIUS_M * math.cos(math.radians(lat)))
    return lat + math.degrees(dlat), lon + math.degrees(dlon)


def ne_offset(lat1: float, lon1: float, lat2: float, lon2: float) -> tuple[float, float]:
    """North/east metres from point 1 to point 2."""
    mean_lat = math.radians((lat1 + lat2) / 2.0)
    d_north = math.radians(lat2 - lat1) * EARTH_RADIUS_M
    d_east = math.radians(lon2 - lon1) * EARTH_RADIUS_M * math.cos(mean_lat)
    return d_north, d_east


def distance_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Horizontal distance in metres."""
    dn, de = ne_offset(lat1, lon1, lat2, lon2)
    return math.hypot(dn, de)


def distance_3d_m(lat1: float, lon1: float, alt1: float,
                  lat2: float, lon2: float, alt2: float) -> float:
    """3D distance in metres (altitudes in the same reference)."""
    dn, de = ne_offset(lat1, lon1, lat2, lon2)
    return math.sqrt(dn * dn + de * de + (alt2 - alt1) ** 2)


def bearing_deg(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Bearing from point 1 to point 2, degrees clockwise from north, in [0, 360)."""
    dn, de = ne_offset(lat1, lon1, lat2, lon2)
    return math.degrees(math.atan2(de, dn)) % 360.0


def body_to_ne(forward: float, right: float, heading_deg: float) -> tuple[float, float]:
    """Rotate a body-frame offset (forward, right) into north/east using a heading."""
    h = math.radians(heading_deg)
    d_north = forward * math.cos(h) - right * math.sin(h)
    d_east = forward * math.sin(h) + right * math.cos(h)
    return d_north, d_east
