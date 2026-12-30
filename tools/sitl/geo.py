"""Local east/north metres <-> WGS84 latitude/longitude (1e-7 degree integers).

Uses the same spherical model as ArduPilot, so a metre in our trajectory is a
metre inside the autopilot and the conversion itself adds no error apart from
rounding to 1e-7 degree (at most 0.6 cm). Source, tag Copter-4.7.3:
  libraries/AP_Math/definitions.h     RADIUS_OF_EARTH 6378100 (m)
  libraries/AP_Common/Location.h      LATLON_TO_M = 1e-7 * DEG_TO_RAD * RADIUS_OF_EARTH
  libraries/AP_Common/Location.cpp    get_distance_NE(): north = dlat * LATLON_TO_M,
                                      east = dlng * LATLON_TO_M * cos(mid latitude)
Not valid across the +/-180 degree meridian or near the poles; neither occurs
for a show field.
"""

import math

RADIUS_OF_EARTH_M = 6378100.0
LATLON_TO_M = 1.0e-7 * math.pi / 180.0 * RADIUS_OF_EARTH_M


def _longitude_scale(lat_e7):
    return math.cos(lat_e7 * 1.0e-7 * math.pi / 180.0)


class LocalFrame:
    """East/north offsets from a fixed origin, e.g. the home position."""

    def __init__(self, lat0_e7: int, lon0_e7: int):
        self.lat0_e7 = int(lat0_e7)
        self.lon0_e7 = int(lon0_e7)

    def to_latlon_e7(self, east_m: float, north_m: float):
        lat_e7 = self.lat0_e7 + north_m / LATLON_TO_M
        scale = _longitude_scale((self.lat0_e7 + lat_e7) / 2.0)
        lon_e7 = self.lon0_e7 + east_m / (LATLON_TO_M * scale)
        return round(lat_e7), round(lon_e7)

    def to_en(self, lat_e7: int, lon_e7: int):
        north_m = (lat_e7 - self.lat0_e7) * LATLON_TO_M
        scale = _longitude_scale((self.lat0_e7 + lat_e7) / 2.0)
        east_m = (lon_e7 - self.lon0_e7) * LATLON_TO_M * scale
        return east_m, north_m
