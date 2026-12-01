from __future__ import annotations

from enum import IntEnum
import math
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from rclpy.time import Time


class NavMode(IntEnum):
    STOP = 0
    DANCE = 1
    TRACKING = 2
    FINDING = 3
    TRAVERSAL = 4
    APPROACH = 5
    FOLLOWING = 6
    TRAJECTORY = 7


def normalize_angle(angle: float) -> float:
    """Binds the radians from [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def has_timed_out(last_update: Time | None, timeout: float, now: Time) -> bool:
    """Check if update has timed out or not."""
    if last_update is None:
        return True
    since_last_update = (now - last_update).nanoseconds * 1e-9
    return since_last_update > timeout
