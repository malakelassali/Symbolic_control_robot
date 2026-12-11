from itertools import product
from math import inf, nextafter, pi
import unittest

from tests import _support
from symbolic_control import Box, ControlGrid, GridConfig, RobotConfig, UniformStateGrid, paper_config


class DiscretizationTests(unittest.TestCase):
    def setUp(self):
        self.cfg = RobotConfig()
        self.grid_cfg = GridConfig((4, 5, 6))
        self.grid = UniformStateGrid(self.cfg, self.grid_cfg)

    def test_all_small_grid_id_and_center_round_trips(self):
        self.assertEqual(self.grid.n_cells, 120)
        for xi in self.grid.iter_state_ids():
            self.assertEqual(self.grid.indices_to_id(self.grid.id_to_indices(xi)), xi)
            self.assertEqual(self.grid.q(self.grid.cell_center(xi)), xi)

    def test_paper_counts_and_control_order(self):
        cfg, counts = paper_config()
        grid = UniformStateGrid(cfg, counts)
        controls = ControlGrid(cfg, counts)
        self.assertEqual((grid.n_cells, grid.n_states, controls.n_controls), (300000, 300001, 15))
        expected = tuple(product((0.25, 0.625, 1.0), (-1.0, -0.5, 0.0, 0.5, 1.0)))
        self.assertEqual(tuple(controls.p(i) for i in controls.iter_control_ids()), expected)
        self.assertEqual(grid.id_to_indices(300000), (99, 99, 29))

    def test_domain_endpoints_and_true_exits(self):
        self.assertNotEqual(self.grid.q((0, 0, 0)), 0)
        self.assertNotEqual(self.grid.q((10, 10, 0)), 0)
        self.assertEqual(self.grid.id_to_indices(self.grid.q((10, 10, 0)))[:2], (3, 4))
        self.assertEqual(self.grid.q((nextafter(10, inf), 5, 0)), 0)
        self.assertEqual(self.grid.q((nextafter(0, -inf), 5, 0)), 0)

    def test_internal_edges_and_heading_alias(self):
        self.assertEqual(self.grid.id_to_indices(self.grid.q((2.5, 2, 0)))[:2], (1, 1))
        self.assertEqual(self.grid.q((5, 5, pi)), self.grid.q((5, 5, -pi)))
        for k, angle in enumerate(self.grid.edges[2][:-1]):
            self.assertEqual(self.grid.id_to_indices(self.grid.q((1, 1, angle)))[2], k)

    def test_closed_face_and_periodic_intersection(self):
        face = Box((2.5, 1, 0.1), (2.5, 1, 0.2))
        self.assertEqual({self.grid.id_to_indices(xi)[0]
                          for xi in self.grid.iter_intersecting_cells(face)}, {0, 1})
        seam = Box((1, 1, pi), (1, 1, pi))
        angular = {self.grid.id_to_indices(xi)[2] for xi in self.grid.iter_intersecting_cells(seam)}
        self.assertEqual(angular, {0, 5})
        self.assertEqual(list(self.grid.iter_intersecting_cells(Box((11, 1, 0), (12, 2, 1)))), [])

    def test_intersection_matches_brute_force_away_from_seam(self):
        query = Box((1, 1, -0.7), (6, 8, 0.6))
        expected = {xi for xi in self.grid.iter_state_ids() if self.grid.cell_bounds(xi).intersects(query)}
        self.assertEqual(set(self.grid.iter_intersecting_cells(query)), expected)

    def test_invalid_ids_points_and_counts(self):
        for xi in [0, -1, 121, True, 1.0]:
            with self.subTest(xi=xi), self.assertRaises(ValueError):
                self.grid.cell_bounds(xi)
        with self.assertRaises(ValueError):
            self.grid.q((1, 2, float("nan")))
        for counts in [(0, 2, 3), (2, 3), (True, 2, 3), (2.0, 2, 3)]:
            with self.subTest(counts=counts), self.assertRaises(ValueError):
                GridConfig(state_counts=counts)
        for counts in [(3, 0), (3,), (True, 5), (3, 2.5)]:
            with self.subTest(control_counts=counts), self.assertRaises(ValueError):
                GridConfig(control_counts=counts)
        controls = ControlGrid(self.cfg, self.grid_cfg)
        with self.assertRaises(ValueError):
            controls.p(15)

    def test_single_value_controls_use_midpoints(self):
        controls = ControlGrid(self.cfg, GridConfig(control_counts=(1, 1)))
        self.assertEqual(controls.p(0), (0.625, 0.0))


if __name__ == "__main__":
    unittest.main()
