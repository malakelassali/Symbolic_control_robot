import json
import unittest

from tests import _support
from examples.transition_examples import load_toy_model, make_robot, robot_successors, toy_successors
from examples.region_examples import toy_label
from scripts.inspect_abstraction import handoff_payload


class HandoffTests(unittest.TestCase):
    def test_toy_graph_is_total_and_contains_a_mixed_action(self):
        fixture = load_toy_model()
        states, safe = set(fixture["states"]), set(fixture["safe_states"])
        for xi in states:
            for sigma in fixture["controls"]:
                successors = toy_successors(xi, sigma, fixture)
                self.assertTrue(successors)
                self.assertLessEqual(successors, states)
        mixed = toy_successors(3, 0, fixture)
        self.assertTrue(mixed & safe)
        self.assertFalse(mixed <= safe)
        self.assertLessEqual(toy_successors(3, 1, fixture), safe)

    def test_toy_has_expected_one_step_target_predecessors(self):
        fixture = load_toy_model()
        target = set(fixture["target_states"])
        predecessors = {xi for xi in fixture["states"] if any(
            toy_successors(xi, sigma, fixture) <= target for sigma in fixture["controls"])}
        self.assertEqual(predecessors, {4, 5})
        self.assertEqual(toy_label(2, fixture), "R1")
        self.assertEqual(toy_label(3, fixture), "R2")
        self.assertEqual(toy_label(5, fixture), "R3")
        self.assertEqual(toy_label(6, fixture), "R4")

    def test_robot_outside_state_is_absorbing_and_invalid_controls_are_rejected(self):
        model, grid, controls = make_robot()
        self.assertEqual(robot_successors(0, 0, grid=grid, controls=controls, model=model), {0})
        with self.assertRaises(ValueError):
            robot_successors(0, 15, grid=grid, controls=controls, model=model)

    def test_sample_payload_is_explicitly_partial_and_json_serializable(self):
        payload = json.loads(json.dumps(handoff_payload(), allow_nan=False))
        self.assertFalse(payload["complete_transition_table"])
        self.assertFalse(payload["numerics"]["certified"])
        self.assertEqual(len(payload["records"]), 3)
        cases = {record["case"]: record for record in payload["records"]}
        self.assertEqual(len(cases["angular_wraparound"]["reachable_boxes"]), 2)
        self.assertFalse(cases["angular_wraparound"]["outside_possible"])
        self.assertIn(0, cases["workspace_exit"]["candidate_successors"])

    def test_checked_in_sample_matches_current_api(self):
        path = _support.ROOT / "examples" / "data" / "abstraction_demo.json"
        self.assertTrue(path.is_file(), "Regenerate the sample using scripts/inspect_abstraction.py")
        self.assertEqual(json.loads(path.read_text(encoding="utf-8")),
                         json.loads(json.dumps(handoff_payload())))


if __name__ == "__main__":
    unittest.main()
