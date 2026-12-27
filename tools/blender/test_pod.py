import math
import unittest

import framing
import pod

RADIUS = 0.9
PARTS = {
    name: getattr(pod, name)()
    for name in (
        "body_shell",
        "canopy_shell",
        "undertray",
        "wing",
        "wing_mounts",
        "fin",
        "vents",
        "seams",
        "lamp_housings",
        "lamps",
        "tail_lamps",
    )
} | {"one mark": pod.marks(1), "two marks": pod.marks(2)}


class Pod(unittest.TestCase):
    def test_every_part_is_within_the_disk_and_hides_none_of_the_ring(self):
        inside = min(math.hypot(x, y) for x, y, _ in pod.ring(RADIUS).points)
        for name, mesh in PARTS.items():
            for x, y, z in mesh.points:
                self.assertGreater(z, 0.0, name)
                # A camera sees a high point as if it were this much farther north.
                self.assertLess(math.hypot(x, y) + z * math.tan(framing.TILT), inside, name)

    def test_the_ring_ends_at_the_disk(self):
        reach = [math.hypot(x, y) for x, y, _ in pod.ring(RADIUS).points]
        self.assertAlmostEqual(max(reach), RADIUS, places=12)
        self.assertAlmostEqual(min(reach), RADIUS - 0.024, places=12)
        self.assertTrue(
            all(math.hypot(x, y) < RADIUS - 0.024 for x, y, _ in pod.chevron(RADIUS).points)
        )

    def test_the_size(self):
        sizes = [
            max(p[i] for part in PARTS.values() for p in part.points)
            - min(p[i] for part in PARTS.values() for p in part.points)
            for i in range(3)
        ]
        for size, expected in zip(sizes, (1.56, 1.02, 0.44)):
            self.assertAlmostEqual(size, expected, delta=0.05)

    def test_nose_and_tail(self):
        self.assertGreater(min(x for x, _, _ in PARTS["lamps"].points), 0.5)
        self.assertLess(max(x for x, _, _ in PARTS["wing"].points), -0.5)
        self.assertGreater(min(x for x, _, _ in pod.chevron(RADIUS).points), 0.7)

    def test_the_number_of_marks(self):
        self.assertEqual(len(PARTS["two marks"].points), 2 * len(PARTS["one mark"].points))


if __name__ == "__main__":
    unittest.main()
