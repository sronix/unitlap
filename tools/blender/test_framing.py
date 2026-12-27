import math
import unittest

import framing
import pod


def directions(count=48):
    return [(math.cos(math.tau * i / count), math.sin(math.tau * i / count)) for i in range(count)]


class Framing(unittest.TestCase):
    def test_close_vehicles_share_the_midpoint(self):
        for x, y in directions():
            for apart in (0.0, 0.5, 3.6):
                a, b = (3.0, -7.0), (3.0 + apart * x, -7.0 + apart * y)
                for seen in (framing.target(a, b), framing.target(b, a)):
                    self.assertAlmostEqual(seen[0], 3.0 + apart * x / 2, places=12)
                    self.assertAlmostEqual(seen[1], -7.0 + apart * y / 2, places=12)

    def test_a_vehicle_is_never_far_from_the_middle(self):
        before = 0.0
        for i in range(1, 8000):
            away = framing.target((0.0, 0.0), (i / 100, 0.0))[0]
            self.assertGreaterEqual(away, before - 1e-12)
            self.assertLess(away - before, 0.0051)  # no cut
            self.assertLessEqual(away, framing.FARTHEST + 1e-12)
            before = away

    def test_vehicle_and_ring_stay_within_the_inset(self):
        parts = [
            pod.body_shell(),
            pod.canopy_shell(),
            pod.wing(),
            pod.wing_mounts(),
            pod.fin(),
            pod.undertray(),
            pod.ring(0.9),
        ]
        # The outline of all parts is enough: how far they reach at each height.
        reach = {}
        for x, y, z in (point for part in parts for point in part.points):
            level = math.ceil(z * 50) / 50
            reach[level] = max(reach.get(level, 0.0), math.hypot(x, y))
        for x, y in directions():
            for apart in (0.0, 2.0, 3.6, 4.0, 5.0, 8.0, 60.0):
                seen = framing.target((0.0, 0.0), (apart * x, apart * y))
                for level, radius in reach.items():
                    for u, v in directions():
                        place = framing.project((radius * u, radius * v, level), seen)
                        for part in place:
                            self.assertGreaterEqual(part, framing.INSET)
                            self.assertLessEqual(part, 1 - framing.INSET)

    def test_the_camera_travels_at_most_twice_as_far_as_the_faster_vehicle(self):
        step = 0.4  # 20 m/s for one frame
        for apart in (0.1, 1.0, 3.5, 3.7, 4.5, 6.0, 30.0):
            for ux, uy in directions(12):
                for vx, vy in directions(12):
                    for other in (0.0, 0.5, 1.0):
                        a, b = (0.0, 0.0), (apart, 0.0)
                        c = (step * ux, step * uy)
                        d = (apart + other * step * vx, other * step * vy)
                        for before, after in (
                            (framing.target(a, b), framing.target(c, d)),
                            (framing.target(b, a), framing.target(d, c)),
                        ):
                            self.assertLessEqual(math.dist(before, after), 2 * step + 1e-9)

    def test_the_view_is_upright_and_to_scale(self):
        self.assertEqual(framing.project((5.0, 6.0, 0.0), (5.0, 6.0)), (0.5, 0.5))
        width = framing.SCALE * 960 / 1080
        self.assertAlmostEqual(width, 7.82, places=2)
        self.assertAlmostEqual(framing.project((width / 2, 0.0, 0.0), (0.0, 0.0))[0], 1.0)
        self.assertGreater(framing.project((0.0, 1.0, 0.0), (0.0, 0.0))[1], 0.5)
        self.assertGreater(framing.project((0.0, 0.0, 1.0), (0.0, 0.0))[1], 0.5)


if __name__ == "__main__":
    unittest.main()
