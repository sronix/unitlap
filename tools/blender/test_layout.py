import math
import unittest

import framing
import layout
import pod
import replay
from documents import document, encoded, run
from test_framing import directions


def contains(polygon, point, margin):
    """Whether a point is inside a convex shape or less than the margin away from its sides."""
    sides = zip(polygon, polygon[1:] + polygon[:1])
    return all(
        ((x1 - x0) * (point[1] - y0) - (y1 - y0) * (point[0] - x0)) / math.dist((x0, y0), (x1, y1))
        > -margin
        for (x0, y0), (x1, y1) in sides
    )


class Layout(unittest.TestCase):
    def test_the_graphics_never_cover_a_vehicle_or_its_ring(self):
        parts = [
            pod.body_shell(),
            pod.canopy_shell(),
            pod.wing(),
            pod.wing_mounts(),
            pod.fin(),
            pod.undertray(),
            pod.ring(0.9),
        ]
        reach = {}
        for x, y, z in (point for part in parts for point in part.points):
            level = math.ceil(z * 50) / 50
            reach[level] = max(reach.get(level, 0.0), math.hypot(x, y))
        width, height = framing.PANEL
        # The far ones move the camera as much as it ever moves.
        for apart in (0.0, 3.6, 5.0, 8.0, 500.0):
            for x, y in directions(24):
                seen = framing.target((0.0, 0.0), (apart * x, apart * y))
                for level, radius in reach.items():
                    for u, v in directions():
                        across, up = framing.project((radius * u, radius * v, level), seen)
                        for panel in range(2):
                            point = ((panel + across) * width, (1 - up) * height)
                            for shape in layout.COVERED:
                                self.assertFalse(contains(shape, point, 5), (point, shape))

    def test_a_vehicle_would_be_noticed_there(self):
        # So that the test above cannot pass because of its geometry.
        for shape in layout.COVERED:
            middle = tuple(sum(values) / len(shape) for values in zip(*shape))
            self.assertTrue(contains(shape, middle, 0))
            self.assertFalse(contains(shape, (480, 540), 0))

    def test_the_map_is_upright_and_has_room_for_everything(self):
        for closed in (False, True):
            drives = replay.parse(
                encoded(
                    document(closed, [run(closed, "exit", 900, 20.0), run(closed, "exit", 9, 1.0)])
                )
            )
            place = layout.course_map(drives)
            left, top, right, bottom = layout.MAP
            for x, y in [
                *drives.road.left,
                *drives.road.right,
                *zip(drives.runs[0].x, drives.runs[0].y),
            ]:
                u, v = place((x, y))
                self.assertTrue(left + layout.RING < u < right - layout.RING)
                self.assertTrue(top + layout.RING < v < bottom - layout.RING)
            (x0, y0), (x1, y1) = place((0.0, 0.0)), place((1.0, 1.0))
            self.assertAlmostEqual(x1 - x0, y0 - y1)
            self.assertGreater(x1, x0)

    def test_the_map_lies_within_its_tab(self):
        tab = [*layout.MAP_TAB[:3], layout.MAP_TAB[3], (1120, 1080), (800, 1080)]
        left, top, right, bottom = layout.MAP
        for corner in ((left, top), (right, top), (right, bottom), (left, bottom)):
            self.assertTrue(contains(tab, corner, 6))

    def test_both_vehicles_can_be_seen_at_the_same_place(self):
        self.assertGreater(layout.RING - layout.RING_WIDTH, layout.DOT)


if __name__ == "__main__":
    unittest.main()
