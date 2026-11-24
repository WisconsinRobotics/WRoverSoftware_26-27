from bisect import bisect_right
import math


# TODO: Implement slew.
# TODO: Make this queue-based, as we go.
class PathFollower:
    def __init__(self, points, lookahead=1.0, tolerance=0.5):
        if not all(math.isfinite(v) and v > 0 for v in (lookahead, tolerance)):
            raise ValueError("Lookahead and tolerance must be positive and finite")
        self.points = []
        for point in points:
            # Store each point as an (east, north) pair in meters.
            point = tuple(point)
            if len(point) != 2 or not all(math.isfinite(v) for v in point):
                raise ValueError("Path coordinates must be finite pairs")
            # Remove consecutive duplicates so projection never divides by zero.
            if not self.points or math.dist(point, self.points[-1]) > 1e-6:
                self.points.append(point)
        if len(self.points) < 2:
            raise ValueError("Path needs at least two distinct points")
        # Lengths are the accumulated lengths of the path.
        self.lengths = [0.0]
        for a, b in zip(self.points, self.points[1:]):
            self.lengths.append(self.lengths[-1] + math.dist(a, b))
        self.lookahead = lookahead
        self.tolerance = tolerance
        # Progress is meters along the route.
        self.progress = 0.0
        self.started = False
        self.complete = False

    @property
    def remaining(self):
        return self.lengths[-1] - self.progress

    def point_at(self, distance) -> tuple[float, float]:
        # What point are we at?
        index = min(bisect_right(self.lengths, distance) - 1, len(self.points) - 2)
        a, b = self.points[index : index + 2]
        # What fraction of the way between these two points have we crossed?
        t = (distance - self.lengths[index]) / (
            self.lengths[index + 1] - self.lengths[index]
        )
        # Interpolate so targets can lie between waypoints.
        return a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])

    def update(self, position):
        if not self.started:
            # If we aren't on the route yet, go to the starting point.
            if math.dist(position, self.points[0]) > self.tolerance:
                return self.points[0]
            self.started = True
        # Upper bound on our search.
        end = min(self.progress + 2.0 * self.lookahead, self.lengths[-1])
        # Begin with the segment containing our previously recorded progress.
        first = min(bisect_right(self.lengths, self.progress) - 1, len(self.points) - 2)
        best_distance, best_progress = math.inf, self.progress
        # Check each pair of points and see if we are closest to the segment it forms.
        for index in range(first, len(self.points) - 1):
            if self.lengths[index] > end:
                break
            a, b = self.points[index : index + 2]
            dx, dy = b[0] - a[0], b[1] - a[1]
            length = self.lengths[index + 1] - self.lengths[index]
            # Projection onto the relevant line segment.
            t = ((position[0] - a[0]) * dx + (position[1] - a[1]) * dy) / length**2
            distance = max(
                self.progress,
                min(end, self.lengths[index] + max(0.0, min(1.0, t)) * length),
            )
            projected = self.point_at(distance)
            error = math.dist(position, projected)
            # Compare straight-line distance from the rover to each candidate.
            if error < best_distance:
                best_distance, best_progress = error, distance
        self.progress = best_progress
        if (
            self.remaining <= self.tolerance
            and math.dist(position, self.points[-1]) <= self.tolerance
        ):  # Done following path.
            self.complete = True
        # Aim ahead of the closest allowed projection.
        return self.point_at(min(self.progress + self.lookahead, self.lengths[-1]))


def archimedean(spacing=3.0, turns=3.0, samples: int = 216):
    count = max(2, samples)
    return [
        (
            spacing * turns * i / count * math.cos(math.tau * turns * i / count),
            spacing * turns * i / count * math.sin(math.tau * turns * i / count),
        )
        for i in range(count + 1)
    ]
