"""Actual run provenance and logged state consistency checks."""

from copy import deepcopy
from importlib.util import find_spec
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from tests import _support
from examples.transition_examples import make_robot
from symbolic_control import RobotRunTrace, save_run_traces
from symbolic_control.run_trace import run_payload, validate_run_payload


class RunTraceTests(unittest.TestCase):
    def make_trace(self, disturbance=(0, 0, 0), name="test run"):
        model, grid, controls = make_robot()
        trace = RobotRunTrace(model, grid, controls, (1.25, 1.25, 0),
                              name=name, controller="explicit test actions")
        trace.step(7, disturbance)
        trace.step(8, (0, 0, 0))
        return trace

    def test_recorder_executes_exactly_one_model_step_per_action(self):
        model, grid, controls = make_robot()
        trace = RobotRunTrace(model, grid, controls, (1.25, 1.25, 0),
                              name="one step", controller="explicit test action")
        with patch.object(model, "step", wraps=model.step) as step:
            result = trace.step(7, (.02, -.01, .03))
        step.assert_called_once_with((1.25, 1.25, 0), (.625, 0), (.02, -.01, .03))
        self.assertEqual(result, (1.895, 1.24, .03))
        self.assertEqual(tuple(trace.steps[0]["next_x"]), result)
        self.assertEqual(trace.state, result)
        validate_run_payload(json.loads(json.dumps(run_payload([trace]))))

    def test_plot_data_is_a_snapshot_and_multiple_runs_save_without_invention(self):
        traces = [self.make_trace(), self.make_trace((.01, .02, -.03), "disturbed test")]
        data = run_payload(traces)
        traces[0].steps[0]["next_x"][0] = -99
        self.assertEqual(data["runs"][0]["steps"][0]["next_x"][0], 1.875)
        validate_run_payload(data)
        with tempfile.TemporaryDirectory() as directory:
            path = save_run_traces([self.make_trace()], Path(directory) / "run.json")
            saved = json.loads(path.read_text(encoding="utf-8"))
            self.assertEqual(len(saved["runs"]), 1)
            self.assertEqual(len(saved["runs"][0]["steps"]), 2)

    def test_invalid_logged_states_controls_disturbances_and_ids_are_rejected(self):
        original = run_payload([self.make_trace()])
        mutations = [
            ("next_x", [8, 8, 0]), ("x", [0, 0, 0]),
            ("u", [1, 1]), ("w", [.2, 0, 0]),
            ("sigma", 20), ("xi", 0), ("next_xi", 0),
        ]
        for key, value in mutations:
            with self.subTest(field=key):
                changed = deepcopy(original)
                changed["runs"][0]["steps"][0][key] = value
                with self.assertRaises(ValueError):
                    validate_run_payload(changed)

    @unittest.skipUnless(find_spec("matplotlib"), "Optional plotting dependency")
    def test_plot_uses_only_recorded_positions_and_true_run_counts(self):
        from scripts.plot_robot_computation import plot_runs
        data = run_payload([self.make_trace(), self.make_trace((.01, .02, 0), "disturbed test")])
        with patch("scripts.plot_robot_computation.finish", side_effect=lambda fig, *_: fig):
            figure = plot_runs(data, "unused.png")
        try:
            self.assertEqual(len(figure.axes), 2)
            for ax, run in zip(figure.axes, data["runs"]):
                states = [run["initial_state"], *[row["next_x"] for row in run["steps"]]]
                self.assertEqual(list(ax.lines[0].get_xdata()), [state[0] for state in states])
                self.assertEqual(list(ax.lines[0].get_ydata()), [state[1] for state in states])
                self.assertIn("2 steps", ax.get_title())
        finally:
            import matplotlib.pyplot as plt
            plt.close(figure)


if __name__ == "__main__":
    unittest.main()
