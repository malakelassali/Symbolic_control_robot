from math import pi
import unittest

from tests import _support
from examples.transition_examples import make_robot
from examples.region_examples import robot_region_info
from symbolic_control import Box, paper_regions, region_relations


class RegionTests(unittest.TestCase):
    def test_exact_paper_coordinates(self):
        regions = paper_regions()
        self.assertEqual(regions["R1"], Box((4, 8.5, -pi), (5, 9.5, pi)))
        self.assertEqual(regions["R2"], Box((8.5, 2, -pi), (9.5, 3, pi)))
        self.assertEqual(regions["R3"], Box((2, 0.5, -pi), (3, 1.5, pi)))
        self.assertEqual(regions["R4"], Box((3, 3, -pi), (7, 7, pi)))

    def test_partial_region_overlap_is_not_certain_membership(self):
        info = region_relations(Box((2.9, 4, -1), (3.1, 5, 1)))
        self.assertIn("R4", info["intersects"])
        self.assertNotIn("R4", info["contained_in"])
        self.assertIn("R4", region_relations(Box((3, 4, -1), (3, 5, 1)))["intersects"])

    def test_target_cell_and_outside_have_distinct_information(self):
        _, grid, _ = make_robot()
        target = robot_region_info(grid.q((4.5, 9, 0)), grid)
        self.assertFalse(target["outside"])
        self.assertIn("R1", target["contained_in"])
        self.assertTrue(robot_region_info(0, grid)["outside"])


if __name__ == "__main__":
    unittest.main()
