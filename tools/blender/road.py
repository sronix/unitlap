"""Lines and strips along the exported road. Nothing here needs Blender."""

import bisect
import math
from typing import NamedTuple

# How far an open road goes on straight at both ends. A camera sees at most about 9 m past
# the last position of a vehicle.
EXTENSION = 16.0


class Mesh(NamedTuple):
    points: list
    faces: list


class Path:
    """The road as a function of the distance along it and the offset to its left."""

    def __init__(self, road):
        self.closed = road.closed
        self.length = road.length
        self._distance = road.distance
        self._center = road.center
        self._left = [_unit(*edges) for edges in zip(road.left, road.right)]
        extension = 0.0 if road.closed else EXTENSION
        self.start, self.end = -extension, road.length + extension

    def at(self, distance, offset=0.0):
        """The point `offset` metres to the left of the center, seen in driving direction."""
        (x, y), (left_x, left_y) = self._frame(distance)
        return x + offset * left_x, y + offset * left_y

    def heading(self, distance):
        _, (left_x, left_y) = self._frame(distance)
        return math.atan2(-left_x, left_y)

    def _frame(self, distance):
        beyond = 0.0
        if self.closed:
            distance %= self.length
        else:
            inside = min(max(distance, 0.0), self.length)
            distance, beyond = inside, distance - inside
        last = len(self._distance) - 2
        i = min(max(bisect.bisect_right(self._distance, distance) - 1, 0), last)
        before, after = self._distance[i : i + 2]
        t = min(max((distance - before) / (after - before), 0.0), 1.0)
        x, y = _between(self._center[i], self._center[i + 1], t)
        left = _unit(_between(self._left[i], self._left[i + 1], t), (0.0, 0.0))
        # The driving direction is the left one turned back by a quarter.
        return (x + beyond * left[1], y - beyond * left[0]), left

    def split(self, length):
        """Distances about `length` apart that divide the road evenly.

        On a circuit the last one is the first one again and their number is even, so that
        two alternating colors meet correctly where it closes.
        """
        count = max(2, 2 * round((self.end - self.start) / length / 2))
        step = (self.end - self.start) / count
        return [self.start + step * i for i in range(count)] + [self.end]

    def sweep(self, profile, spacing=0.1, start=None, end=None):
        """A strip along the road with a cross-section of (offset, height) points.

        The profile goes from left to right for a surface that faces up. The strip of a
        whole circuit closes without a seam.
        """
        whole = start is None and end is None
        start = self.start if start is None else start
        end = self.end if end is None else end
        count = max(1, math.ceil((end - start) / spacing))
        joined = whole and self.closed
        rows = count if joined else count + 1
        points = []
        for row in range(rows):
            distance = start + (end - start) * row / count
            points += [(*self.at(distance, offset), z) for offset, z in profile]
        return Mesh(points, strip_faces(rows, len(profile), joined))


def strip_faces(rows, columns, joined=False):
    """Quads between rows of points. They face up if the rows go left to right, forwards."""
    faces = []
    for row in range(rows if joined else rows - 1):
        a, b = row * columns, (row + 1) % rows * columns
        faces += [(a + i, a + i + 1, b + i + 1, b + i) for i in range(columns - 1)]
    return faces


def _between(a, b, t):
    return a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t


def _unit(to, origin):
    x, y = to[0] - origin[0], to[1] - origin[1]
    length = math.hypot(x, y)
    return x / length, y / length
