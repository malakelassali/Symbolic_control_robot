import unittest

from tests import _support
from examples.transition_examples import robot_successors as reference_successors
from symbolic_control import (
    RobotConfig,
    GridConfig,
    RealModel,
    UniformStateGrid,
    ControlGrid,
)
from symbolic_control.synthesis.symbolic_model import build_transition_table


class SymbolicModelTests(unittest.TestCase):
    def setUp(self):
        robot_cfg = RobotConfig()

        # A deliberately small grid for testing.
        grid_cfg = GridConfig(
            state_counts=(4, 4, 8),
            control_counts=(1, 3),
        )

        self.model = RealModel(robot_cfg)
        self.grid = UniformStateGrid(robot_cfg, grid_cfg)
        self.controls = ControlGrid(robot_cfg, grid_cfg)

        self.transitions = build_transition_table(
            self.grid.iter_state_ids(),
            self.controls.iter_control_ids(),
            self.grid,
            self.controls,
            self.model,
        )

    def test_table_size(self):
        expected = self.grid.n_states * self.controls.n_controls
        self.assertEqual(len(self.transitions), expected)

    def test_outside_is_absorbing(self):
        for sigma in self.controls.iter_control_ids():
            self.assertEqual(self.transitions[(0, sigma)], {0})

    def test_all_entries_match_abstraction_adapter(self):
        for (xi, sigma), successors in self.transitions.items():
            expected = reference_successors(
                xi,
                sigma,
                grid=self.grid,
                controls=self.controls,
                model=self.model,
            )
            self.assertEqual(successors, expected)

    def test_successors_are_nonempty_and_valid(self):
        all_states = set(range(self.grid.n_states))

        for successors in self.transitions.values():
            self.assertTrue(successors)
            self.assertLessEqual(successors, all_states)

    def test_possible_exit_is_preserved(self):
        xi = self.grid.q((9.95, 5, 0))
        sigma = 1  # Straight motion in this test's control grid.
        self.assertIn(0, self.transitions[(xi, sigma)])


if __name__ == "__main__":
    unittest.main()