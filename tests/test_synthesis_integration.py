"""Integration checks for transitions, predecessors, and controller synthesis."""
import unittest

from tests import _support
from examples.transition_examples import load_toy_model, toy_successors
from symbolic_control import (
    RobotConfig, GridConfig, RealModel, UniformStateGrid, ControlGrid,
    synthesize_safety_controller, synthesize_reachability_controller,
)
from symbolic_control.synthesis.predecessor import predecessor
from symbolic_control.synthesis.symbolic_model import build_transition_table


class SynthesisIntegrationTests(unittest.TestCase):
    def check_pipeline(self, states, controls, successors, safe, target):
        # Compare safety synthesis with fixed-point iteration using our Pre.
        expected_safe = set(safe)
        while True:
            updated = set(safe) & predecessor(
                states, controls, successors, expected_safe
            )
            if updated == expected_safe:
                break
            expected_safe = updated

        domain, policy = synthesize_safety_controller(
            states, controls, safe, successors
        )
        self.assertEqual(domain, expected_safe)
        self.assertEqual(set(policy), set(domain))
        for state in domain:
            expected_actions = {
                action for action in controls
                if successors(state, action)
                and successors(state, action) <= domain
            }
            self.assertTrue(expected_actions)
            self.assertEqual(policy[state], expected_actions)

        # Compare reachability synthesis with layers generated using our Pre.
        expected_reach = set(target)
        expected_rank = {state: 0 for state in target}
        layer = 0
        while True:
            updated = expected_reach | predecessor(
                states, controls, successors, expected_reach
            )
            if updated == expected_reach:
                break
            layer += 1
            for state in updated - expected_reach:
                expected_rank[state] = layer
            expected_reach = updated

        reached, progress, ranks = synthesize_reachability_controller(
            states, controls, target, successors
        )
        self.assertEqual(reached, expected_reach)
        self.assertEqual(ranks, expected_rank)
        self.assertEqual(set(progress), set(reached) - set(target))
        for state, actions in progress.items():
            self.assertTrue(actions)
            for action in actions:
                following = successors(state, action)
                self.assertTrue(following)
                for nxt in following:
                    self.assertLess(ranks[nxt], ranks[state])
        return domain, reached, ranks

    def test_toy_pipeline_has_nontrivial_winning_sets(self):
        fixture = load_toy_model()
        states = tuple(fixture['states'])
        controls = tuple(fixture['controls'])

        def successors(state, action):
            return toy_successors(state, action, fixture)

        safe, reached, ranks = self.check_pipeline(
            states, controls, successors,
            set(fixture['safe_states']), set(fixture['target_states']),
        )
        self.assertEqual(safe, {1, 2, 3, 4, 5})
        self.assertEqual(reached, {1, 2, 3, 4, 5})
        self.assertEqual(ranks, {5: 0, 4: 1, 2: 2, 3: 2, 1: 3})

    def test_complete_small_robot_table_connects_to_controllers(self):
        cfg = RobotConfig()
        counts = GridConfig(state_counts=(4, 4, 8), control_counts=(1, 3))
        model = RealModel(cfg)
        grid = UniformStateGrid(cfg, counts)
        control_grid = ControlGrid(cfg, counts)
        states = tuple(range(grid.n_states))
        controls = tuple(control_grid.iter_control_ids())
        table = build_transition_table(
            grid.iter_state_ids(), controls, grid, control_grid, model
        )

        def successors(state, action):
            # Missing entries raise KeyError; never hide an incomplete model.
            return table[(state, action)]

        self.assertEqual(len(table), len(states) * len(controls))
        for following in table.values():
            self.assertTrue(following)
            self.assertLessEqual(following, set(states))
        safe, reached, _ = self.check_pipeline(
            states, controls, successors,
            set(states) - {0}, {grid.q((5, 5, 0))},
        )
        self.assertNotIn(0, safe)
        self.assertNotIn(0, reached)


if __name__ == '__main__':
    unittest.main()
