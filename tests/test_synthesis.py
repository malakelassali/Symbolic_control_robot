"""Universal successor semantics and scalar/vectorized consistency."""

from importlib.util import find_spec
import unittest

from tests import _support
from symbolic_control import (Box, ControlGrid, GridConfig, RealModel, RobotConfig,
                              UniformStateGrid, reachable_set)


@unittest.skipUnless(find_spec("numpy"), "Optional simulation dependency")
class SynthesisTests(unittest.TestCase):
    def test_box_predecessor_matches_every_scalar_successor_on_small_grid(self):
        import numpy as np
        from symbolic_control.mission_synthesis import BoxTransitions
        cfg = RobotConfig()
        gc = GridConfig(state_counts=(6, 5, 6))
        model, grid, controls = RealModel(cfg), UniformStateGrid(cfg, gc), ControlGrid(cfg, gc)
        transitions = BoxTransitions(model, grid, controls)
        rng = np.random.default_rng(48)
        masks = [np.ones(grid.counts, dtype=bool), rng.random(grid.counts)<.96]
        for mask in masks:
            summed = transitions.integral(mask)
            for sigma in controls.iter_control_ids():
                computed = transitions.action_predecessor(summed, sigma)
                for xi in grid.iter_state_ids():
                    enclosure = reachable_set(xi, sigma, grid, controls, model, method="control")
                    successors = {s for box in enclosure.boxes for s in grid.iter_intersecting_cells(box)}
                    expected = bool(successors) and not enclosure.outside_possible and all(
                        mask[grid.id_to_indices(s)] for s in successors)
                    self.assertEqual(bool(computed[grid.id_to_indices(xi)]), expected,
                                     f"xi={xi}, sigma={sigma}")

    def test_reachability_requires_all_successors_and_strict_rank_progress(self):
        import numpy as np
        from symbolic_control.mission_synthesis import reachability
        class TinyTransitions:
            shape = (4, 1, 1)
            controls = ControlGrid(RobotConfig(), GridConfig(control_counts=(1, 1)))
            def integral(self, mask):
                return mask.reshape(-1)
            def action_predecessor(self, mask, sigma):
                # 0 -> 1; 1 -> {2,3}; 2 -> 2; 3 -> 3.
                return np.array([mask[1], mask[2] and mask[3], mask[2], mask[3]]).reshape(self.shape)
        target = np.array([False, False, True, False]).reshape(4, 1, 1)
        ranks, _ = reachability(TinyTransitions(), np.ones_like(target), target)
        self.assertEqual(list(ranks.reshape(-1)), [-1, -1, 0, -1])
        target[3] = True
        ranks, actions = reachability(TinyTransitions(), np.ones_like(target), target)
        self.assertEqual(list(ranks.reshape(-1)), [2, 1, 0, 0])
        self.assertEqual(int(actions[0, 0, 0]), 0)

    def test_control_specific_enclosure_contains_extremes_and_tightens_global(self):
        from itertools import product
        from symbolic_control.overapproximation import reachable_box_unwrapped
        cfg = RobotConfig()
        model = RealModel(cfg)
        cell = Box((1., 2., -.3), (1.1, 2.1, -.1))
        for u in ((.25, 1.), (.25, -.5), (.625, .5), (1., 0.)):
            local = reachable_box_unwrapped(cell, u, model, method="control")
            global_box = reachable_box_unwrapped(cell, u, model)
            self.assertTrue(local.is_subset_of(global_box))
            for x in product(*zip(cell.lower, cell.upper)):
                for w in product(*zip(cfg.disturbance_lower, cfg.disturbance_upper)):
                    self.assertTrue(local.contains(model.step_unwrapped(x, u, w)))

    def test_mission_memory_and_conservative_boundary_labels(self):
        import numpy as np
        from symbolic_control.mission_synthesis import MissionPolicy
        from examples.transition_examples import make_robot
        model, grid, controls = make_robot()
        ranks = [np.ones(grid.counts, dtype=int) for _ in range(4)]
        actions = [np.zeros(grid.counts, dtype=int) for _ in range(4)]
        policy = MissionPolicy(model, grid, controls, ranks, actions)
        self.assertEqual(policy.observe(grid.q((4.5, 9, 0)), 0), 1)
        self.assertEqual(policy.observe(grid.q((9, 2.5, 0)), 3), 2)
        self.assertEqual(policy.observe(grid.q((2.5, 1, 0)), 1), 4)
        self.assertEqual(policy.observe(grid.q((2.5, 1, 0)), 0), 0)
        with self.assertRaises(ValueError):
            policy.observe(grid.q((9, 2.5, 0)), 1)
        # A cell touching R4 at x=3 is rejected even if its center is outside.
        with self.assertRaises(ValueError):
            policy.observe(grid.q((2.6, 4, 0)), 0)

    def test_policy_cache_round_trip_checks_configuration(self):
        from dataclasses import replace
        import numpy as np
        from pathlib import Path
        import tempfile
        from symbolic_control.mission_synthesis import MissionPolicy, load_policy
        from examples.transition_examples import make_robot
        model, grid, controls = make_robot()
        ranks = [np.ones(grid.counts, dtype=np.int32) for _ in range(4)]
        actions = [np.zeros(grid.counts, dtype=np.int16) for _ in range(4)]
        policy = MissionPolicy(model, grid, controls, ranks, actions, branch="R1")
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "policy.npz"
            policy.save(path)
            loaded = load_policy(path, model, grid, controls, branch="R1")
            np.testing.assert_array_equal(loaded.ranks, ranks)
            with self.assertRaises(ValueError):
                load_policy(path, model, grid, controls, branch="R2")
            # A saved policy cannot be reused after the velocity bounds change.
            old_cfg = replace(model.config, control_lower=(0.0, -1.0))
            old_model = RealModel(old_cfg)
            old_grid = UniformStateGrid(old_cfg, grid.grid_config)
            old_controls = ControlGrid(old_cfg, controls.grid_config)
            old_path = Path(folder) / "zero-minimum-policy.npz"
            MissionPolicy(old_model, old_grid, old_controls, ranks, actions, branch="R1").save(old_path)
            with self.assertRaisesRegex(ValueError, "configuration"):
                load_policy(old_path, model, grid, controls, branch="R1")

    def test_feedback_starts_uncommitted_and_latches_the_actual_first_visit(self):
        import numpy as np
        from symbolic_control.mission_synthesis import FeedbackMissionPolicy
        from examples.transition_examples import make_robot
        model, grid, controls = make_robot()
        policy = FeedbackMissionPolicy(model, grid, controls,
            [np.ones(grid.counts, dtype=int) for _ in range(3)],
            [np.zeros(grid.counts, dtype=int) for _ in range(3)])
        # Initialization always means neither visited, irrespective of which
        # downstream rank is shorter. No per-run branch is assigned.
        self.assertEqual(policy.initial_phase(grid.q((.5, 4.5, 0))), 0)
        r1, r2, r3 = (4., 9., 0.), (9., 2.5, 0.), (2.5, 1., 0.)
        self.assertEqual(policy.observe(grid.q(r1), 0, r1), 1)
        self.assertEqual(policy.observe(grid.q(r2), 0, r2), 2)
        self.assertEqual(policy.observe(grid.q(r3), 0, r3), 0)
        self.assertEqual(policy.observe(grid.q(r3), 1, r3), policy.complete_phase)
        self.assertEqual(policy.observe(grid.q(r3), 2, r3), policy.complete_phase)
        with self.assertRaises(ValueError):
            policy.observe(grid.q(r2), 1, r2)
        with self.assertRaises(ValueError):
            policy.observe(grid.q(r1), 2, r1)
        # Same ambiguous boundary cell, different measured membership.
        outside, inside = (3.99, 9, 0), (4., 9, 0)
        self.assertEqual(policy.observe(grid.q(outside), 0, outside), 0)
        self.assertEqual(policy.observe(grid.q(inside), 0, inside), 1)

    def test_feedback_boundary_successors_cover_all_possible_memory_updates(self):
        import numpy as np
        from symbolic_control.mission_synthesis import FeedbackMissionPolicy
        from examples.transition_examples import make_robot
        model, grid, controls = make_robot()
        ranks = [np.ones(grid.counts, dtype=int) for _ in range(3)]
        policy = FeedbackMissionPolicy(model, grid, controls, ranks,
                                       [np.zeros(grid.counts, dtype=int) for _ in range(3)])
        solved = np.zeros(grid.counts, dtype=bool)
        full = grid.id_to_indices(grid.q((4.25, 9, 0)))
        partial = grid.id_to_indices(grid.q((3.99, 9, 0)))
        self.assertTrue(policy.first_stage_successors(solved)[full])
        self.assertFalse(policy.first_stage_successors(solved)[partial])
        solved[partial] = True
        self.assertTrue(policy.first_stage_successors(solved)[partial])
        ranks[1][partial] = -1
        self.assertFalse(policy.first_stage_successors(solved)[partial])
        with self.assertRaises(RuntimeError):
            policy.successor_ranks(grid.indices_to_id(partial), 0)

    def test_feedback_cache_rejects_the_old_startup_branch_policy(self):
        import numpy as np
        from pathlib import Path
        import tempfile
        from symbolic_control.mission_synthesis import FeedbackMissionPolicy, MissionPolicy, load_policy
        from examples.transition_examples import make_robot
        model, grid, controls = make_robot()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "policy.npz"
            policy = FeedbackMissionPolicy(model, grid, controls,
                [np.ones(grid.counts, dtype=int) for _ in range(3)],
                [np.zeros(grid.counts, dtype=int) for _ in range(3)])
            policy.save(path)
            restored = load_policy(path, model, grid, controls)
            self.assertEqual(restored.metadata()["branch"], "uncommitted")
            legacy = MissionPolicy(model, grid, controls,
                [np.ones(grid.counts, dtype=int) for _ in range(4)],
                [np.zeros(grid.counts, dtype=int) for _ in range(4)])
            legacy.save(path)
            with self.assertRaises(ValueError):
                load_policy(path, model, grid, controls)


if __name__ == "__main__":
    unittest.main()
