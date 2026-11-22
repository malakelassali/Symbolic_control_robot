from dataclasses import replace
from math import pi
import unittest

from tests import _support
from symbolic_control import RobotConfig, RealModel, wrap_angle


class RobotModelTests(unittest.TestCase):
    def setUp(self):
        self.model = RealModel(RobotConfig())

    def assertVectorAlmostEqual(self, actual, expected):
        for a, b in zip(actual, expected):
            self.assertAlmostEqual(a, b, places=12)

    def test_straight_motion(self):
        self.assertVectorAlmostEqual(self.model.step((1, 2, 0), (1, 0), (0, 0, 0)), (2, 2, 0))
        self.assertVectorAlmostEqual(self.model.step((1, 2, pi / 2), (1, 0), (0, 0, 0)),
                                     (1, 3, pi / 2))

    def test_old_heading_is_used_for_position(self):
        self.assertVectorAlmostEqual(self.model.step((1, 2, 0), (1, 1), (0, 0, 0)), (2, 2, 1))

    def test_minimum_linear_speed_is_accepted_and_lower_speeds_are_rejected(self):
        self.assertVectorAlmostEqual(self.model.step((1, 2, 0), (0.25, 0.5), (0.02, -0.01, 0)),
                                     (1.27, 1.99, 0.5))
        for speed in (0.0, 0.249999):
            with self.subTest(speed=speed), self.assertRaises(ValueError):
                self.model.step((1, 2, 0), (speed, 0), (0, 0, 0))

    def test_nonunit_tau_scales_motion_and_disturbance(self):
        model = RealModel(replace(RobotConfig(), tau=0.5))
        self.assertVectorAlmostEqual(model.step((1, 2, 0), (1, 0.5), (0.02, -0.04, 0.02)),
                                     (1.51, 1.98, 0.26))

    def test_wrapping_and_unwrapped_variant(self):
        raw = self.model.step_unwrapped((1, 2, pi - 0.1), (0.25, 1), (0, 0, 0))
        wrapped = self.model.step((1, 2, pi - 0.1), (0.25, 1), (0, 0, 0))
        self.assertGreater(raw[2], pi)
        self.assertAlmostEqual(wrapped[2], wrap_angle(raw[2]))
        self.assertEqual(raw[:2], wrapped[:2])

    def test_positions_are_not_clipped(self):
        self.assertGreater(self.model.step((9.9, 2, 0), (1, 0), (0, 0, 0))[0], 10)

    def test_invalid_vectors_and_bounds(self):
        for x, u, w in [((1, 2), (1, 0), (0, 0, 0)),
                         ((1, 2, 0), (-0.01, 0), (0, 0, 0)),
                         ((1, 2, 0), (1, 0), (0.06, 0, 0)),
                         ((1, 2, float("nan")), (1, 0), (0, 0, 0))]:
            with self.subTest(x=x, u=u, w=w), self.assertRaises(ValueError):
                self.model.step(x, u, w)
        self.assertFalse(self.model.valid_control((float("inf"), 0)))
        self.assertFalse(self.model.valid_disturbance((0, 0)))


if __name__ == "__main__":
    unittest.main()
