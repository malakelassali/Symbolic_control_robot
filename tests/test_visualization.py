"""Validate the demonstration against the real model and mission geometry."""

import unittest

from tests import _support
from scripts.visualize_robot import build_demo, segment_touches_box
from symbolic_control import ControlGrid, RealModel, demo_config, paper_regions


class VisualizationTests(unittest.TestCase):
    def test_routes_use_actual_discrete_dynamics_and_ordered_exclusive_visits(self):
        config, grid_config = demo_config()
        model, controls = RealModel(config), ControlGrid(config, grid_config)
        regions = paper_regions()
        for branch in ("R1", "R2"):
            with self.subTest(branch=branch):
                rows = build_demo(branch)
                other = "R2" if branch == "R1" else "R1"
                first_visit = next(i for i, row in enumerate(rows) if branch in row["labels"])
                goal_visit = next(i for i, row in enumerate(rows) if "R3" in row["labels"])
                self.assertLess(first_visit, goal_visit)
                self.assertEqual(rows[-1]["phase"], "Complete")
                for before, after in zip(rows, rows[1:]):
                    self.assertEqual(tuple(after["u"]), controls.p(after["sigma"]))
                    self.assertEqual(tuple(after["x"]),
                                     model.step(before["x"], after["u"], (0, 0, 0)))
                    self.assertGreater(after["xi"], 0)
                    for forbidden in ("R4", other):
                        self.assertFalse(segment_touches_box(
                            before["x"], after["x"], regions[forbidden]))

    def test_closed_segment_contact_including_box_faces(self):
        box = paper_regions()["R4"]
        self.assertTrue(segment_touches_box((0, 5), (10, 5), box))
        self.assertTrue(segment_touches_box((1, 3), (3, 3), box))
        self.assertTrue(segment_touches_box((4, 4), (4, 4), box))
        self.assertFalse(segment_touches_box((1, 2), (8, 2), box))
        self.assertFalse(segment_touches_box((1, 1), (1, 1), box))


if __name__ == "__main__":
    unittest.main()
