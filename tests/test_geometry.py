from math import pi
import random
import unittest

from tests import _support
from symbolic_control import Box, ReachableSet, split_angle_box, wrap_angle


class GeometryTests(unittest.TestCase):
    def test_closed_box_operations(self):
        box = Box((0, 1), (2, 3))
        self.assertEqual(box.center, (1, 2))
        self.assertEqual(box.radius, (1, 1))
        self.assertTrue(box.contains((0, 3)))
        self.assertTrue(box.intersects(Box((2, 2), (4, 4))))
        self.assertFalse(box.intersects(Box((2.1, 2), (4, 4))))
        self.assertTrue(box.is_subset_of(Box((-1, 0), (3, 4))))

    def test_invalid_boxes(self):
        for lo, hi in [((1,), (0,)), ((0, 0), (1,)), ((0,), (float("inf"),))]:
            with self.subTest(lo=lo), self.assertRaises(ValueError):
                Box(lo, hi)
        with self.assertRaises(ValueError):
            Box((0,), (1,)).intersects(Box((0, 0), (1, 1)))

    def test_angle_normalization(self):
        self.assertEqual(wrap_angle(pi), -pi)
        self.assertEqual(wrap_angle(-pi), -pi)
        self.assertEqual(wrap_angle(0.5), 0.5)
        self.assertAlmostEqual(wrap_angle(3 * pi), -pi)
        with self.assertRaises(ValueError):
            wrap_angle(float("nan"))

    def test_seam_crossing_and_exact_endpoint(self):
        for lo, hi in [(pi - 0.02, pi + 0.03), (-pi - 0.03, -pi + 0.02),
                       (pi - 0.02, pi), (-pi - 0.03, -pi),
                       (3 * pi - 0.02, 3 * pi), (pi, pi), (-pi, -pi)]:
            with self.subTest(lo=lo, hi=hi):
                boxes = split_angle_box(Box((1, 2, lo), (2, 3, hi)))
                reachable = ReachableSet(boxes, False)
                for theta in [lo, hi, (lo + hi) / 2]:
                    self.assertTrue(reachable.contains((1.5, 2.5, theta)))
                self.assertTrue(all(-pi <= box.lower[2] <= box.upper[2] <= pi for box in boxes))

    def test_full_turn(self):
        boxes = split_angle_box(Box((1, 2, -10), (2, 3, 10)))
        self.assertEqual(len(boxes), 1)
        self.assertEqual((boxes[0].lower[2], boxes[0].upper[2]), (-pi, pi))

    def test_split_contains_shifted_interior_samples(self):
        rng = random.Random(28)
        for _ in range(100):
            lo = rng.uniform(-10 * pi, 10 * pi)
            hi = lo + rng.uniform(0.01, 2 * pi - 0.01)
            enclosure = ReachableSet(split_angle_box(Box((0, 0, lo), (1, 1, hi))), False)
            for theta in [lo, hi] + [lo + (hi - lo) * j / 20 for j in range(1, 20)]:
                self.assertTrue(enclosure.contains((0.5, 0.5, theta)))


if __name__ == "__main__":
    unittest.main()
