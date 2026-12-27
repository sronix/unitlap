"""Where the graphics of the broadcast are, in pixels from the upper left corner.

What lies on the images of the cameras is here, so that the tests can compare it with
the places that a vehicle can reach. Nothing here needs another package.
"""

import framing

WIDTH, HEIGHT = 2 * framing.PANEL[0], framing.PANEL[1]

TOP = 88  # height of the band with the clock
INTRO = 148  # and of the band and the strip below it, before the start
BOTTOM = 940  # where the band with the drivers begins
DRIVER_WIDTH = 800
DRIVERS_X = (0, WIDTH - DRIVER_WIDTH)
DIVIDER = 4

MAP_TAB = [(800, BOTTOM), (836, 800), (1084, 800), (1120, BOTTOM)]
MAP = (830, 812, 1090, 1068)
# Drive 2 is a ring around the dot of drive 1, so both can be seen at the same place.
DOT, RING, RING_WIDTH = 6, 12, 4


def _box(left, top, right, bottom):
    return [(left, top), (right, top), (right, bottom), (left, bottom)]


# Everything that covers a part of the cameras' images, as convex shapes.
COVERED = [
    _box(0, 0, WIDTH, INTRO),
    _box(0, BOTTOM, WIDTH, HEIGHT),
    _box((WIDTH - DIVIDER) / 2, 0, (WIDTH + DIVIDER) / 2, HEIGHT),
    MAP_TAB,
]


class Plan:
    """Fits points of the world into a box, to scale and with +y up."""

    def __init__(self, points, box, margin):
        xs, ys = zip(*points)
        left, top, right, bottom = box
        width, height = right - left - 2 * margin, bottom - top - 2 * margin
        self.scale = min(width / max(max(xs) - min(xs), 1.0), height / max(max(ys) - min(ys), 1.0))
        self.world = (max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2
        self.middle = (left + right) / 2, (top + bottom) / 2

    def __call__(self, point):
        return (
            self.middle[0] + (point[0] - self.world[0]) * self.scale,
            self.middle[1] - (point[1] - self.world[1]) * self.scale,
        )


def course_map(replay):
    """The plan for the small map. It has room for the road and for both whole drives."""
    points = [*replay.road.left, *replay.road.right]
    for run in replay.runs:
        points += zip(run.x, run.y)
    return Plan(points, MAP, RING + 1)
