import math
import unittest

import replay
from documents import document, encoded
from road import EXTENSION, Path


def path(closed):
    road = replay.parse(encoded(document(closed))).road
    return Path(road), road


def normal_z(mesh, face):
    a, b, c = (mesh.points[i] for i in face[:3])
    return (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])


class Road(unittest.TestCase):
    def test_it_goes_through_the_exported_points(self):
        for closed in (False, True):
            line, road = path(closed)
            for i, distance in enumerate(road.distance[:-1]):
                for offset, expected in ((0.0, road.center), (2.0, road.left), (-2.0, road.right)):
                    self.assertLess(math.dist(line.at(distance, offset), expected[i]), 1e-9)

    def test_an_open_road_goes_on_straight_at_both_ends(self):
        line, _ = path(False)
        self.assertEqual((line.start, line.end), (-EXTENSION, 20.0 + EXTENSION))
        for distance in (line.start, -1.0, 21.0, line.end):
            x, y = line.at(distance, 2.0)
            self.assertAlmostEqual(x, -25.0 + distance)
            self.assertAlmostEqual(y, 2.0)
            self.assertAlmostEqual(line.heading(distance), 0.0)

    def test_a_circuit_closes_without_a_seam(self):
        line, _ = path(True)
        self.assertLess(math.dist(line.at(0.0, 2.0), line.at(line.length, 2.0)), 1e-9)
        strip = line.sweep([(2.0, 0.0), (-2.0, 0.0)])
        self.assertEqual(len(strip.faces), len(strip.points) // 2)
        used = [i for face in strip.faces for i in face]
        self.assertTrue(all(used.count(i) == 2 for i in (0, 1, len(strip.points) - 1)))

    def test_alternating_blocks_meet_where_a_circuit_closes(self):
        for closed in (False, True):
            line, _ = path(closed)
            borders = line.split(0.5)
            self.assertEqual(len(borders) % 2, 1)
            self.assertEqual((borders[0], borders[-1]), (line.start, line.end))
            self.assertAlmostEqual(borders[1] - borders[0], 0.5, delta=0.02)

    def test_strips_face_up(self):
        for closed in (False, True):
            strip = path(closed)[0].sweep([(1.0, 0.0), (-1.0, 0.0)])
            self.assertTrue(all(normal_z(strip, face) > 0 for face in strip.faces))


if __name__ == "__main__":
    unittest.main()
