from collections.abc import Iterable
from collections import deque
from itertools import islice
import math

EPSILON = 1e-6


# TODO: Implement slew.
class PathFollower:
    def __init__(self, points=(), lookahead=1.0, tolerance=0.5):
        if not all(math.isfinite(v) and v > 0 for v in (lookahead, tolerance)):
            raise ValueError("Lookahead and tolerance must be positive and finite")
        self.points = deque()
        self.lengths = deque()
        self.extend(points)
        self.lookahead = lookahead
        self.tolerance = tolerance
        # Progress is meters along the route.
        self.progress = 0.0
        self.started = False

    def append(self, point: Iterable[float]):
        """Add a single waypoint to the queue."""
        point = tuple(point)
        if len(point) != 2 or not all(math.isfinite(v) for v in point):
            raise ValueError(f"Invalid format for point: {point}")
        if self.points:
            length = math.dist(self.points[-1], point)
            # We don't need waypoints too close to each other.
            if length <= EPSILON:
                return
            distance = self.lengths[-1] + length
        else:
            distance = 0.0
        self.points.append(point)
        self.lengths.append(distance)

    def extend(self, points: Iterable[Iterable[float]]):
        """Add a list of waypoints to queue."""
        for point in points:
            self.append(point)

    @property
    def remaining(self) -> float:
        """Meters remaining in the current queue."""
        return self.lengths[-1] - self.progress if self.lengths else 0.0

    def point_at(self, distance: float) -> tuple[float, float] | None:
        """Find the position along the path after distance meters."""
        if not self.points:
            return None
        # If we are behind the first point in queue, go to that point first.
        if distance <= self.lengths[0]:
            return self.points[0]
        for a, b, start, end in self.segments():
            if distance <= end:
                # Interpolate within the segment we are currently traveling between.
                t = (distance - start) / (end - start)
                return a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])
        return self.points[-1]

    def segments(
        self,
    ) -> Iterable[tuple[tuple[float, float], tuple[float, float], float, float]]:
        """Iterate on pairs of points and their lengths along the path."""
        return zip(
            self.points,
            islice(self.points, 1, None),
            self.lengths,
            islice(self.lengths, 1, None),
        )

    def update(self, position: tuple[float, float]):
        if not self.points:
            return None
        if not self.started:
            # If we aren't on the route yet, go to the starting point.
            if math.dist(position, self.points[0]) > self.tolerance:
                return self.points[0]
            self.started = True
        # Upper bound on our search.
        end = min(self.progress + 2.0 * self.lookahead, self.lengths[-1])
        best_error, best_progress = math.inf, self.progress
        # The head is the current segment; everything behind it was consumed.
        for a, b, start, finish in self.segments():
            if start > end:
                break
            dx, dy = b[0] - a[0], b[1] - a[1]
            length = finish - start
            t = ((position[0] - a[0]) * dx + (position[1] - a[1]) * dy) / length**2
            distance = max(
                self.progress,
                min(end, start + max(0.0, min(1.0, t)) * length),
            )
            segment_t = (distance - start) / length
            # Projection onto the relevant line segment.
            projected = a[0] + segment_t * dx, a[1] + segment_t * dy
            error = math.dist(position, projected)
            # Compare straight-line distance from the rover to each candidate.
            if error < best_error:
                best_error, best_progress = error, distance
        self.progress = best_progress
        # Remove any crossed waypoints.
        while len(self.points) > 1 and self.lengths[1] <= self.progress:
            self.points.popleft()
            self.lengths.popleft()
        if (
            self.remaining <= self.tolerance
            and math.dist(position, self.points[-1]) <= self.tolerance
        ):
            return None
        # Aim ahead of the closest allowed projection.
        return self.point_at(min(self.progress + self.lookahead, self.lengths[-1]))


def archimedean(
    spacing: float = 3.0, turns: float = 3.0, samples: int = 216
) -> list[tuple[float, float]]:
    count = max(2, samples)
    return [
        (
            spacing * turns * i / count * math.cos(math.tau * turns * i / count),
            spacing * turns * i / count * math.sin(math.tau * turns * i / count),
        )
        for i in range(count + 1)
    ]
