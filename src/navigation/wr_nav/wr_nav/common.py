from __future__ import annotations

from enum import IntEnum
import math
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from geometry_msgs.msg import Point, Pose, Pose2D
    from rclpy.time import Time

MM_TO_M = 0.001


class NavMode(IntEnum):
    STOP = 0
    DANCE = 1
    TRACKING = 2
    FINDING = 3
    TRAVERSAL = 4
    APPROACH = 5
    FOLLOWING = 6
    TRAJECTORY = 7


def is_valid_point(point: Point | Pose | Pose2D | None) -> bool:
    """Check that all fields are finite."""
    if point is None:
        return False
    for field in point.get_fields_and_field_types():
        value = getattr(point, field)
        if hasattr(value, "get_fields_and_field_types"):
            if not is_valid_point(value):
                return False
        elif not math.isfinite(value):
            return False
    return True


def normalize_angle(angle: float) -> float:
    """Binds the radians from [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def has_timed_out(last_update: Time | None, timeout: float, now: Time) -> bool:
    """Check if update has timed out or not."""
    if last_update is None:
        return True
    since_last_update = (now - last_update).nanoseconds * 1e-9
    return since_last_update > timeout
