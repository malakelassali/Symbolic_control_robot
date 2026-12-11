"""User geometry reaches every mission stage, cache, log and plot."""

from contextlib import redirect_stderr, redirect_stdout
from copy import deepcopy
from importlib.util import find_spec
from io import StringIO
import json
from math import pi
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from tests import _support
from examples.transition_examples import make_robot
from scripts.run_robot import main, prompt_zones
from symbolic_control import Box, RobotZones, RobotRunTrace, paper_regions
from symbolic_control.run_trace import run_payload, validate_run_payload


def custom_zones():
    data = RobotZones.default().to_dict()
    data["R1"] = {"lower": [1, 7.5], "upper": [2, 8.5]}
    data["R4"] = {"lower": [4, 3], "upper": [7, 6]}
    return RobotZones.from_dict(data)


class ZoneInputTests(unittest.TestCase):
    def test_default_round_trip_and_normalization(self):
        zones = RobotZones.default()
        self.assertEqual(dict(zones.regions), paper_regions())
        restored = RobotZones.from_dict(json.loads(json.dumps(zones.to_dict())))
        self.assertEqual(restored, zones)
        self.assertEqual(restored.fingerprint, zones.fingerprint)
        self.assertNotEqual(custom_zones().fingerprint, zones.fingerprint)
        with self.assertRaises(TypeError):
            zones.regions["R1"] = zones.regions["R2"]

    def test_requires_exactly_four_named_rectangles(self):
        for data in ([], {}, {"R1": {}}, {**RobotZones.default().to_dict(), "R5": {}}):
            with self.subTest(data=data), self.assertRaisesRegex(ValueError, "exactly four"):
                RobotZones.from_dict(data)

    def test_rejects_bad_bounds_dimensions_and_heading_constraints(self):
        for lower, upper in (([1, 1], [1, 2]), ([2, 1], [1, 2]),
                             ([1, 1], [2]), ([1, 1, 0], [2, 2, pi]),
                             ([float("nan"), 1], [2, 2]), ([1, 1], [float("inf"), 2]),
                             ("12", [2, 2]), ([1], [2])):
            data = RobotZones.default().to_dict()
            data["R1"] = {"lower": lower, "upper": upper}
            with self.subTest(lower=lower, upper=upper), self.assertRaises(ValueError):
                RobotZones.from_dict(data)

    def test_rejects_overlap_and_closed_boundary_contact(self):
        for lower, upper in (([3, 4], [5, 5]), ([2, 4], [3, 5])):
            data = RobotZones.default().to_dict()
            data["R1"] = {"lower": lower, "upper": upper}
            with self.subTest(lower=lower), self.assertRaisesRegex(ValueError, "overlap or touch"):
                RobotZones.from_dict(data)

    def test_rejects_outside_workspace_and_goals_without_whole_cells(self):
        model, grid, _ = make_robot()
        data = RobotZones.default().to_dict()
        data["R1"] = {"lower": [-1, 8], "upper": [1, 9]}
        with self.assertRaisesRegex(ValueError, "workspace"):
            RobotZones.from_dict(data).validate_grid(grid)
        data["R1"] = {"lower": [1.01, 8.01], "upper": [1.2, 8.2]}
        with self.assertRaisesRegex(ValueError, "no whole grid cell"):
            RobotZones.from_dict(data).validate_grid(grid)

    def test_interactive_input_retries_bad_entries(self):
        model, _, _ = make_robot()
        responses = ["bad", "nan 8 5 9", "4 8.5 5 9.5", "8.5, 2, 9.5, 3",
                     "2 .5 3 1.5", "4 9 5 10", "3 3 7 7"]
        with patch("builtins.input", side_effect=responses), redirect_stdout(StringIO()) as out:
            zones = prompt_zones(model.config)
        self.assertEqual(zones, RobotZones.default())
        self.assertIn("Try again", out.getvalue())

    def test_validate_only_accepts_utf8_bom_and_saves_normalized_input(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "zones.json"
            output = Path(folder) / "results"
            path.write_text(json.dumps(custom_zones().to_dict()), encoding="utf-8-sig")
            with redirect_stdout(StringIO()):
                main(["--zones", str(path), "--validate-only", "--output-dir", str(output)])
            self.assertEqual(RobotZones.load(output / "robot-zones.json"), custom_zones())
            self.assertEqual(list(output.glob("*.npz")), [])

    def test_invalid_input_fails_before_synthesis_or_output(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "zones.json"
            path.write_text('{"R1": {}}', encoding="utf-8")
            output = Path(folder) / "results"
            with redirect_stderr(StringIO()), self.assertRaises(SystemExit) as error:
                main(["--zones", str(path), "--output-dir", str(output)])
            self.assertEqual(error.exception.code, 2)
            self.assertFalse(output.exists())

    def test_unsafe_initial_cell_is_rejected_before_synthesis(self):
        # This point is outside R4, but its cell touches the closed R4 face.
        with tempfile.TemporaryDirectory() as folder:
            with redirect_stderr(StringIO()) as error, self.assertRaises(SystemExit):
                main(["--profile", "demo", "--initial", "2.6", "4", "0",
                      "--validate-only", "--output-dir", folder])
            self.assertIn("cell may intersect forbidden R4", error.getvalue())
            self.assertFalse((Path(folder) / "robot-zones.json").exists())

    def test_trace_uses_custom_zones_and_rejects_mixed_missions(self):
        model, grid, controls = make_robot()
        trace = RobotRunTrace(model, grid, controls, (.5, 4.5, 0),
                              name="custom", controller="test", zones=custom_zones())
        trace.step(7, (0, 0, 0))
        payload = run_payload([trace])
        self.assertEqual(payload["regions"]["R1"]["lower"], (1., 7.5, -pi))
        validate_run_payload(json.loads(json.dumps(payload)))
        other = RobotRunTrace(model, grid, controls, (.5, 4.5, 0),
                              name="default", controller="test")
        with self.assertRaisesRegex(ValueError, "zones"):
            run_payload([trace, other])
        invalid = deepcopy(payload)
        invalid["regions"].pop("R4")
        with self.assertRaises(ValueError):
            validate_run_payload(invalid)


@unittest.skipUnless(find_spec("numpy"), "Optional simulation dependency")
class ZoneSynthesisTests(unittest.TestCase):
    def test_custom_masks_match_scalar_geometry_for_every_cell(self):
        from symbolic_control.mission_synthesis import region_masks
        _, grid, _ = make_robot()
        zones = custom_zones()
        contained, intersects = region_masks(grid, zones)
        for xi in grid.iter_state_ids():
            ix, iy, _ = grid.id_to_indices(xi)
            cell = grid.cell_bounds(xi)
            for name, box in zones.regions.items():
                self.assertEqual(bool(contained[name][ix, iy, 0]), cell.is_subset_of(box))
                self.assertEqual(bool(intersects[name][ix, iy, 0]), cell.intersects(box))

    def test_observation_and_cache_use_custom_geometry(self):
        import numpy as np
        from symbolic_control.mission_synthesis import FeedbackMissionPolicy, load_policy
        model, grid, controls = make_robot()
        zones = custom_zones()
        policy = FeedbackMissionPolicy(model, grid, controls,
            [np.ones(grid.counts, dtype=np.int32) for _ in range(3)],
            [np.zeros(grid.counts, dtype=np.int16) for _ in range(3)], zones=zones)
        state = (1.5, 8, 0)
        self.assertEqual(policy.observe(grid.q(state), 0, state), 1)
        old_r1 = (4.5, 9, 0)
        self.assertEqual(policy.observe(grid.q(old_r1), 0, old_r1), 0)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "custom.npz"
            policy.save(path)
            restored = load_policy(path, model, grid, controls, zones=zones)
            self.assertEqual(restored.zones, zones)
            with self.assertRaisesRegex(ValueError, "configuration"):
                load_policy(path, model, grid, controls)

    def test_forced_branch_solves_only_two_stages_and_matches_reference(self):
        import numpy as np
        from symbolic_control.mission_synthesis import BoxTransitions, reachability, region_masks, synthesize_mission
        model, grid, controls = make_robot()
        zones = custom_zones()
        for branch, before, after, other in (("R1", 0, 1, "R2"), ("R2", 3, 2, "R1")):
            stages = set()
            with patch("symbolic_control.mission_synthesis.reachability", wraps=reachability) as solve:
                policy = synthesize_mission(model, grid, controls, branch=branch, zones=zones,
                    progress=lambda stage, *_: stages.add(stage))
                self.assertEqual(solve.call_count, 2)
            transitions = BoxTransitions(model, grid, controls)
            contained, intersects = region_masks(grid, zones)
            safe = ~intersects["R4"] & ~intersects[other]
            expected_after, _ = reachability(transitions, safe, contained["R3"])
            expected_before, _ = reachability(transitions, safe, contained[branch] & (expected_after >= 0))
            np.testing.assert_array_equal(policy.ranks[after], expected_after)
            np.testing.assert_array_equal(policy.ranks[before], expected_before)
            for unused in set(range(4)) - {before, after}:
                self.assertTrue((policy.ranks[unused] == -1).all())

    def test_feedback_optimized_masks_match_original_solver(self):
        import numpy as np
        from symbolic_control.mission_synthesis import BoxTransitions, reachability, region_masks, synthesize_mission
        model, grid, controls = make_robot()
        zones = custom_zones()
        policy = synthesize_mission(model, grid, controls, zones=zones)
        contained, intersects = region_masks(grid, zones)
        target = ((contained["R1"] & (policy.ranks[1] >= 0))
                  | (contained["R2"] & (policy.ranks[2] >= 0)))
        ranks, actions = reachability(BoxTransitions(model, grid, controls), ~intersects["R4"], target,
                                      successor_mask=policy.first_stage_successors)
        np.testing.assert_array_equal(policy.ranks[0], ranks)
        np.testing.assert_array_equal(policy.actions[0], actions)

    def test_empty_goal_skips_transition_queries(self):
        import numpy as np
        from symbolic_control.mission_synthesis import BoxTransitions, reachability
        model, grid, controls = make_robot()
        transitions = BoxTransitions(model, grid, controls)
        with patch.object(transitions, "action_predecessor") as query:
            ranks, actions = reachability(transitions, True, np.zeros(grid.counts, dtype=bool))
        query.assert_not_called()
        self.assertTrue((ranks == -1).all())
        self.assertTrue((actions == -1).all())


if __name__ == "__main__":
    unittest.main()
