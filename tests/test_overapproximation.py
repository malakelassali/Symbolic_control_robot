from dataclasses import replace
from itertools import product
from math import pi
import random
import unittest

from tests import _support
from examples.transition_examples import make_robot, robot_successors
from symbolic_control import (Box, ControlGrid, GridConfig, UniformStateGrid, RealModel,
                              derivative_bounds, iter_reachable_sets,
                              reachable_box_unwrapped, reachable_set)


def corners(box):
    return product(*zip(box.lower, box.upper))


class OverapproximationTests(unittest.TestCase):
    def test_paper_derivative_bounds_and_known_radii(self):
        model, grid, controls = make_robot("paper")
        dx, dw = derivative_bounds(model, controls.p(12))
        self.assertEqual(dx, ((1, 0, 1), (0, 1, 1), (0, 0, 1)))
        self.assertEqual(dw, ((1, 0, 0), (0, 1, 0), (0, 0, 1)))
        self.assertEqual(derivative_bounds(model, (0.25, 0))[0][0][2], 0.25)
        raw = reachable_box_unwrapped(grid.cell_bounds(grid.q((1, 1, 0))), controls.p(12), model)
        for actual, expected in zip(raw.radius, (0.1 + pi / 30, 0.1 + pi / 30, 0.05 + pi / 30)):
            self.assertAlmostEqual(actual, expected, places=9)

    def test_corners_and_disturbance_extremes_reach_valid_symbolic_successors(self):
        # Covers both numerical enclosure and the transition adapter, including
        # whole source-cell closures, periodic endpoints and workspace exits.
        for profile in ("demo", "paper"):
            model, grid, controls = make_robot(profile)
            selected = {grid.q(point) for point in
                        [(0, 0, -pi), (10, 10, pi - 0.001), (4.5, 9, 0),
                         (9.95, 5, 0), (1, 1, -pi + 0.01), (1, 1, pi - 0.01)]}
            disturbance_box = Box(model.config.disturbance_lower, model.config.disturbance_upper)
            for xi in selected:
                for sigma in controls.iter_control_ids():
                    enclosure = reachable_set(xi, sigma, grid, controls, model)
                    successors = robot_successors(xi, sigma, grid=grid, controls=controls, model=model)
                    self.assertTrue(successors)
                    for point in corners(grid.cell_bounds(xi)):
                        for disturbance in corners(disturbance_box):
                            nxt = model.step(point, controls.p(sigma), disturbance)
                            self.assertTrue(enclosure.contains(nxt), (profile, xi, sigma, point, disturbance))
                            self.assertIn(grid.q(nxt), successors)

    def test_seeded_random_containment_with_asymmetric_disturbance_and_tau(self):
        base, _, _ = make_robot()
        cfg = replace(base.config, tau=0.4, disturbance_lower=(-0.02, -0.01, -0.03),
                      disturbance_upper=(0.04, 0.05, 0.01))
        model = RealModel(cfg)
        counts = GridConfig((8, 8, 10))
        grid, controls = UniformStateGrid(cfg, counts), ControlGrid(cfg, counts)
        rng = random.Random(20261028)
        for _ in range(100):
            xi = rng.randrange(1, grid.n_cells + 1)
            sigma = rng.randrange(controls.n_controls)
            cell = grid.cell_bounds(xi)
            enclosure = reachable_set(xi, sigma, grid, controls, model)
            for _ in range(20):
                point = tuple(rng.uniform(lo, hi) for lo, hi in zip(cell.lower, cell.upper))
                disturbance = tuple(rng.uniform(lo, hi) for lo, hi in
                                    zip(cfg.disturbance_lower, cfg.disturbance_upper))
                self.assertTrue(enclosure.contains(model.step(point, controls.p(sigma), disturbance)))

    def test_interior_trigonometric_extremum_is_enclosed(self):
        model, _, _ = make_robot()
        cell = Box((1, 2, -0.1), (1, 2, 0.1))
        raw = reachable_box_unwrapped(cell, (1, 0), model)
        self.assertTrue(raw.contains(model.step_unwrapped((1, 2, 0), (1, 0), (0.05, 0, 0))))

    def test_wrapping_is_not_workspace_exit_and_positions_remain_unclipped(self):
        model, grid, controls = make_robot()
        wrapped = reachable_set(grid.q((2.25, 2.25, pi - 0.01)), 12, grid, controls, model)
        self.assertEqual(len(wrapped.boxes), 2)
        self.assertFalse(wrapped.outside_possible)
        exited = reachable_set(grid.q((9.95, 5, 0)), 12, grid, controls, model)
        self.assertTrue(exited.outside_possible)
        self.assertTrue(any(box.upper[0] > 10 for box in exited.boxes))

    def test_stream_is_selective_and_rejects_outside_source(self):
        model, grid, controls = make_robot()
        records = list(iter_reachable_sets(grid, controls, model, state_ids=[1, 2]))
        self.assertEqual(len(records), 30)
        self.assertEqual(records[0][:2], (1, 0))
        self.assertEqual(records[-1][:2], (2, 14))
        with self.assertRaises(ValueError):
            reachable_set(0, 0, grid, controls, model)

    def test_mismatched_configurations_are_rejected(self):
        model, grid, controls = make_robot()
        other_model = RealModel(replace(model.config, tau=0.5))
        with self.assertRaises(ValueError):
            reachable_set(1, 0, grid, controls, other_model)
        other_controls = ControlGrid(model.config, GridConfig((4, 4, 4)))
        with self.assertRaises(ValueError):
            reachable_set(1, 0, grid, other_controls, model)


if __name__ == "__main__":
    unittest.main()
