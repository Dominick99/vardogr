"""Local flat-earth (ENU: East-North-Up) coordinate helpers for JSBSim."""

from __future__ import annotations

import math

EARTH_RADIUS_M = 6_371_000.0
FEET_TO_METERS = 0.3048
METERS_TO_FEET = 1.0 / FEET_TO_METERS
MPS_TO_KNOTS = 1.9438444924406048
KNOTS_TO_MPS = 1.0 / MPS_TO_KNOTS


class LocalENUFrame:
    """Converts between JSBSim geodetic (lat, lon, alt) and local ENU meters.

    Uses a tangent-plane approximation around a reference origin, which is
    accurate to well under a meter over typical drone flight distances (a few km).
    """

    def __init__(self, origin_lat_deg: float = 40.0, origin_lon_deg: float = -105.0):
        self.origin_lat_deg = origin_lat_deg
        self.origin_lon_deg = origin_lon_deg
        self._cos_origin_lat = math.cos(math.radians(origin_lat_deg))

    def enu_to_geodetic(
        self, east_m: float, north_m: float, up_m: float
    ) -> tuple[float, float, float]:
        """Convert local (east, north, up) in meters to (lat_deg, lon_deg, alt_m)."""
        dlat_rad = north_m / EARTH_RADIUS_M
        dlon_rad = east_m / (EARTH_RADIUS_M * self._cos_origin_lat)
        lat_deg = self.origin_lat_deg + math.degrees(dlat_rad)
        lon_deg = self.origin_lon_deg + math.degrees(dlon_rad)
        return lat_deg, lon_deg, up_m

    def geodetic_to_enu(
        self, lat_deg: float, lon_deg: float, alt_m: float
    ) -> tuple[float, float, float]:
        """Convert (lat_deg, lon_deg, alt_m) to local (east, north, up) in meters."""
        dlat_rad = math.radians(lat_deg - self.origin_lat_deg)
        dlon_rad = math.radians(lon_deg - self.origin_lon_deg)
        north_m = dlat_rad * EARTH_RADIUS_M
        east_m = dlon_rad * EARTH_RADIUS_M * self._cos_origin_lat
        return east_m, north_m, alt_m


def wrap_angle_deg(angle_deg: float) -> float:
    """Wrap an angle in degrees to [-180, 180)."""
    return (angle_deg + 180.0) % 360.0 - 180.0


def bearing_deg(from_east: float, from_north: float, to_east: float, to_north: float) -> float:
    """Compute compass bearing (0 deg = North, 90 deg = East) in [0, 360)."""
    de = to_east - from_east
    dn = to_north - from_north
    return math.degrees(math.atan2(de, dn)) % 360.0
