from dataclasses import replace
from math import pi
import unittest

from tests import _support
from symbolic_control import RobotConfig, demo_config, paper_config


class ConfigTests(unittest.TestCase):
    def test_profiles_explicitly_differ_in_grid_and_minimum_speed(self):
        robot, grid = paper_config()
        demo_robot, demo_grid = demo_config()
        self.assertEqual(replace(robot, control_lower=(0.0, -1.0)), demo_robot)
        self.assertEqual(robot.control_lower, (0.25, -1.0))
        self.assertEqual(demo_robot.control_lower, (0.0, -1.0))
        self.assertEqual(grid.state_counts, (100, 100, 30))
        self.assertEqual(demo_grid.state_counts, (20, 20, 12))
        self.assertEqual(grid.control_counts, demo_grid.control_counts)

    def test_invalid_physical_configuration(self):
        cases = [{"tau": 0}, {"tau": float("inf")},
                 {"state_lower": (0, 0)}, {"state_upper": (0, 10, pi)},
                 {"control_lower": (2, -1)}, {"disturbance_lower": (1, 1, 1)},
                 {"state_lower": (0, 0, 0)}]
        for case in cases:
            with self.subTest(case=case), self.assertRaises(ValueError):
                RobotConfig(**case)


if __name__ == "__main__":
    unittest.main()
