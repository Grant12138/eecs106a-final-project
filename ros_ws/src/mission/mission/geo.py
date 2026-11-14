"""Latitude and longitude to PX4 local NED, the same way PX4 does it."""

import math
from typing import Tuple

# PX4's lib/geo: CONSTANTS_RADIUS_OF_EARTH
EARTH_RADIUS = 6371000.0


def project(lat: float, lon: float, ref_lat: float, ref_lon: float) -> Tuple[float, float]:
    """
    Return (north, east) in meters of (lat, lon) relative to (ref_lat, ref_lon).

    Azimuthal equidistant projection, copied from PX4's MapProjection::project
    (src/lib/geo/geo.cpp), so the result matches PX4's own local frame when the
    reference is VehicleLocalPosition's ref_lat and ref_lon.
    """
    lat_rad, lon_rad = math.radians(lat), math.radians(lon)
    ref_lat_rad, ref_lon_rad = math.radians(ref_lat), math.radians(ref_lon)
    sin_lat, cos_lat = math.sin(lat_rad), math.cos(lat_rad)
    cos_d_lon = math.cos(lon_rad - ref_lon_rad)
    arg = math.sin(ref_lat_rad) * sin_lat + math.cos(ref_lat_rad) * cos_lat * cos_d_lon
    c = math.acos(max(-1.0, min(1.0, arg)))
    k = c / math.sin(c) if c > 0.0 else 1.0
    north = k * (math.cos(ref_lat_rad) * sin_lat
                 - math.sin(ref_lat_rad) * cos_lat * cos_d_lon) * EARTH_RADIUS
    east = k * cos_lat * math.sin(lon_rad - ref_lon_rad) * EARTH_RADIUS
    return north, east


def reproject(north: float, east: float, ref_lat: float, ref_lon: float) -> Tuple[float, float]:
    """Return (lat, lon) of a local (north, east) point; the inverse of project()."""
    x_rad, y_rad = north / EARTH_RADIUS, east / EARTH_RADIUS
    c = math.hypot(x_rad, y_rad)
    ref_lat_rad, ref_lon_rad = math.radians(ref_lat), math.radians(ref_lon)
    if c == 0.0:
        return ref_lat, ref_lon
    sin_c, cos_c = math.sin(c), math.cos(c)
    lat_rad = math.asin(cos_c * math.sin(ref_lat_rad) + x_rad * sin_c * math.cos(ref_lat_rad) / c)
    lon_rad = ref_lon_rad + math.atan2(
        y_rad * sin_c,
        c * math.cos(ref_lat_rad) * cos_c - x_rad * math.sin(ref_lat_rad) * sin_c)
    return math.degrees(lat_rad), math.degrees(lon_rad)
