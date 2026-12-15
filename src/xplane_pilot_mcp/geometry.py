"""WGS84 runway geometry independent of image visibility and aircraft attitude.

The supplied reference elevation is a flat-runway approximation rather than a
surveyed runway elevation profile. Reference provenance is reported separately.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

_A = 6_378_137.0
_F = 1 / 298.257223563
_B = _A * (1 - _F)


@dataclass(frozen=True, slots=True)
class GeoPoint:
    latitude_deg: float
    longitude_deg: float
    elevation_m: float = 0.0

    def __post_init__(self) -> None:
        if not all(math.isfinite(v) for v in (self.latitude_deg, self.longitude_deg, self.elevation_m)):
            raise ValueError("Coordinates must be finite")
        if not -90 <= self.latitude_deg <= 90 or not -180 <= self.longitude_deg <= 180:
            raise ValueError("Latitude/longitude outside their valid ranges")

    def to_dict(self) -> dict[str, float]:
        return {"latitude_deg": self.latitude_deg, "longitude_deg": self.longitude_deg, "elevation_m": self.elevation_m}


def wrap_degrees(angle: float) -> float:
    """Signed angular difference, in [-180, 180)."""
    return (angle + 180) % 360 - 180


def geodesic_inverse(lat1: float, lon1: float, lat2: float, lon2: float) -> tuple[float, float]:
    """WGS84 Vincenty distance and initial true bearing.

    Coincident points have bearing zero. Near-antipodal non-convergence uses a
    mean-radius spherical fallback; runway/approach distances converge normally.
    """
    GeoPoint(lat1, lon1)
    GeoPoint(lat2, lon2)
    u1 = math.atan((1 - _F) * math.tan(math.radians(lat1)))
    u2 = math.atan((1 - _F) * math.tan(math.radians(lat2)))
    su1, cu1, su2, cu2 = math.sin(u1), math.cos(u1), math.sin(u2), math.cos(u2)
    longitude = math.radians(wrap_degrees(lon2 - lon1))
    lam = longitude
    for _ in range(100):
        sl, cl = math.sin(lam), math.cos(lam)
        ss = math.hypot(cu2 * sl, cu1 * su2 - su1 * cu2 * cl)
        cs = su1 * su2 + cu1 * cu2 * cl
        if ss < 1e-15:
            if cs > 0:
                return 0.0, 0.0
            break
        sigma = math.atan2(ss, cs)
        sa = cu1 * cu2 * sl / ss
        c2a = max(0.0, 1 - sa * sa)
        c2sm = cs - 2 * su1 * su2 / c2a if c2a > 1e-15 else 0.0
        coefficient = _F / 16 * c2a * (4 + _F * (4 - 3 * c2a))
        previous = lam
        lam = longitude + (1 - coefficient) * _F * sa * (
            sigma + coefficient * ss * (c2sm + coefficient * cs * (-1 + 2 * c2sm * c2sm))
        )
        if abs(lam - previous) < 1e-12:
            u2coef = c2a * (_A * _A - _B * _B) / (_B * _B)
            aa = 1 + u2coef / 16384 * (4096 + u2coef * (-768 + u2coef * (320 - 175 * u2coef)))
            bb = u2coef / 1024 * (256 + u2coef * (-128 + u2coef * (74 - 47 * u2coef)))
            delta = bb * ss * (c2sm + bb / 4 * (
                cs * (-1 + 2 * c2sm * c2sm)
                - bb / 6 * c2sm * (-3 + 4 * ss * ss) * (-3 + 4 * c2sm * c2sm)
            ))
            bearing = math.degrees(math.atan2(cu2 * math.sin(lam), cu1 * su2 - su1 * cu2 * math.cos(lam))) % 360
            return _B * aa * (sigma - delta), bearing
    p1, p2 = math.radians(lat1), math.radians(lat2)
    hav = math.sin((p2 - p1) / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(longitude / 2) ** 2
    distance = 6_371_008.8 * 2 * math.atan2(math.sqrt(min(1, hav)), math.sqrt(max(0, 1 - hav)))
    bearing = math.degrees(math.atan2(math.sin(longitude) * math.cos(p2),
                                    math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(longitude))) % 360
    return distance, bearing


def geodesic_direct(latitude_deg: float, longitude_deg: float, bearing_deg: float,
                    distance_m: float, elevation_m: float = 0.0) -> GeoPoint:
    """Destination on WGS84; negative distances are supported."""
    GeoPoint(latitude_deg, longitude_deg, elevation_m)
    if not math.isfinite(bearing_deg) or not math.isfinite(distance_m):
        raise ValueError("Bearing and distance must be finite")
    if distance_m < 0:
        bearing_deg += 180
        distance_m = -distance_m
    alpha = math.radians(bearing_deg)
    sa1, ca1 = math.sin(alpha), math.cos(alpha)
    tu1 = (1 - _F) * math.tan(math.radians(latitude_deg))
    cu1 = 1 / math.sqrt(1 + tu1 * tu1)
    su1 = tu1 * cu1
    sigma1 = math.atan2(tu1, ca1)
    sa = cu1 * sa1
    c2a = 1 - sa * sa
    u2 = c2a * (_A * _A - _B * _B) / (_B * _B)
    aa = 1 + u2 / 16384 * (4096 + u2 * (-768 + u2 * (320 - 175 * u2)))
    bb = u2 / 1024 * (256 + u2 * (-128 + u2 * (74 - 47 * u2)))
    sigma = distance_m / (_B * aa)
    for _ in range(100):
        c2sm = math.cos(2 * sigma1 + sigma)
        ss, cs = math.sin(sigma), math.cos(sigma)
        delta = bb * ss * (c2sm + bb / 4 * (
            cs * (-1 + 2 * c2sm * c2sm)
            - bb / 6 * c2sm * (-3 + 4 * ss * ss) * (-3 + 4 * c2sm * c2sm)
        ))
        new = distance_m / (_B * aa) + delta
        if abs(new - sigma) < 1e-12:
            sigma = new
            break
        sigma = new
    ss, cs = math.sin(sigma), math.cos(sigma)
    temporary = su1 * ss - cu1 * cs * ca1
    latitude = math.atan2(su1 * cs + cu1 * ss * ca1,
                          (1 - _F) * math.hypot(sa, temporary))
    lam = math.atan2(ss * sa1, cu1 * cs - su1 * ss * ca1)
    coefficient = _F / 16 * c2a * (4 + _F * (4 - 3 * c2a))
    longitude = lam - (1 - coefficient) * _F * sa * (sigma + coefficient * ss * (
        math.cos(2 * sigma1 + sigma) + coefficient * cs * (-1 + 2 * math.cos(2 * sigma1 + sigma) ** 2)
    ))
    return GeoPoint(math.degrees(latitude), wrap_degrees(longitude_deg + math.degrees(longitude)), elevation_m)
