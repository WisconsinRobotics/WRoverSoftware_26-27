from __future__ import annotations

from collections.abc import Iterable, Iterator
from dataclasses import dataclass
import math
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from geometry_msgs.msg import Point, Pose2D

EARTH_RADIUS = 6371000.0


def wrap_degrees(angle: float) -> float:
    """Wrap degrees to [-180, 180)."""
    return (angle + 180.0) % 360.0 - 180.0


def geo_to_dpos(
    start: GeoPos | Point | Pose2D,
    end: GeoPos | Point | Pose2D,
) -> tuple[float, float]:
    """Approximate east/north displacement in meters."""
    if not isinstance(start, GeoPos):
        start = GeoPos.from_point(start)
    if not isinstance(end, GeoPos):
        end = GeoPos.from_point(end)
    dlat = math.radians(end.lat - start.lat)
    dlon = math.radians(wrap_degrees(end.lon - start.lon))
    # Latitude midpoint
    mid_lat = math.radians((start.lat + end.lat) / 2)
    return dlon * EARTH_RADIUS * math.cos(mid_lat), dlat * EARTH_RADIUS


@dataclass(frozen=True)
class GeoPos:
    lat: float
    lon: float

    def __post_init__(self):
        if not (
            math.isfinite(self.lat)
            and -90.0 < self.lat < 90.0
            and math.isfinite(self.lon)
            and -180.0 <= self.lon <= 180.0
        ):
            raise ValueError("Invalid geographic position.")

    def __iter__(self) -> Iterator[float]:
        """Unpack as (lat, lon), in degrees."""
        yield self.lat
        yield self.lon

    @classmethod
    def from_point(cls, point: Point | Pose2D) -> GeoPos:
        """Read latitude and longitude from a Point or Pose2D."""
        if hasattr(point, "position"):
            point = point.position
        return cls(point.x, point.y)

    @classmethod
    def from_iter(cls, coordinates: Iterable[float]) -> GeoPos:
        """Construct from any iterable latitude/longitude pair."""
        values = tuple(coordinates)
        if len(values) != 2:
            raise ValueError(
                f"Coordinates needs to have exactly 2 values, found {len(values)}."
            )
        return cls(*values)

    def to(self, other: GeoPos | Point | Pose2D) -> tuple[float, float]:
        """Return approximate east/north displacement in meters."""
        return geo_to_dpos(self, other)

    def angle_to(self, other: GeoPos | Point | Pose2D) -> float:
        """Heading to another position, CCW positive."""
        east, north = self.to(other)
        return math.atan2(north, east)

    def dist_to(self, other: GeoPos | Point | Pose2D) -> float:
        """Horizontal distance to another geographic position, in meters."""
        return math.hypot(*self.to(other))

    def interpolate(self, other: GeoPos, t: float) -> GeoPos:
        longitude = wrap_degrees(other.lon - self.lon)
        return GeoPos(
            self.lat + t * (other.lat - self.lat),
            wrap_degrees(self.lon + t * longitude),
        )
