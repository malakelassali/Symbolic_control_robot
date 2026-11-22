"""Record actual robot steps for plotting, without selecting any controls."""

from dataclasses import asdict
from copy import deepcopy
import json
from pathlib import Path

from .discretization import ControlGrid, UniformStateGrid
from .geometry import as_vector
from .zones import RobotZones
from .robot_model import RealModel


class RobotRunTrace:
    """Wrap model.step and retain its actual inputs and returned states.

    The caller (normally a controller) supplies every control and disturbance.
    This recorder does not choose a path or generate random disturbances.
    """

    def __init__(self, model, grid, controls, initial_state, *, name, controller, zones=None):
        if model.config != grid.robot_config or model.config != controls.robot_config:
            raise ValueError("The model, grid and controls must share a configuration")
        if grid.grid_config != controls.grid_config:
            raise ValueError("State and control grids must share a grid configuration")
        if not isinstance(name, str) or not name.strip():
            raise ValueError("A run name is required")
        if not isinstance(controller, str) or not controller.strip():
            raise ValueError("Identify the controller that supplies the actions")
        self.model, self.grid, self.controls = model, grid, controls
        self.zones = RobotZones.default() if zones is None else zones
        self.zones.validate_workspace(model.config)
        self.initial_state = as_vector(initial_state, 3, "initial state")
        self.state = self.initial_state
        self.name, self.controller = name, controller
        self.steps = []
        self.termination = None

    def step(self, sigma, disturbance):
        """Execute exactly one actual model update with the supplied action."""
        control = self.controls.p(sigma)
        w = as_vector(disturbance, 3, "disturbance")
        successor = self.model.step(self.state, control, w)
        self.steps.append({
            "x": list(self.state), "xi": self.grid.q(self.state),
            "sigma": sigma, "u": list(control), "w": list(w),
            "next_x": list(successor), "next_xi": self.grid.q(successor),
        })
        self.state = successor
        return successor

    def to_run(self):
        return {"name": self.name, "controller": self.controller,
                "initial_state": list(self.initial_state),
                "steps": deepcopy(self.steps), "termination":deepcopy(self.termination)}

    def save(self, path):
        return save_run_traces([self], path)


def run_payload(traces):
    """Bundle recorded runs, e.g. one nominal and fifty actual disturbed runs."""
    traces = list(traces)
    if not traces:
        raise ValueError("At least one recorded run is required")
    first = traces[0]
    for trace in traces:
        if (trace.model.config != first.model.config
                or trace.grid.grid_config != first.grid.grid_config
                or trace.zones != first.zones):
            raise ValueError("All recorded runs must share the same configuration and zones")
    return {
        "schema_version": "robot-run-0.1",
        "robot_config": asdict(first.model.config),
        "grid_config": asdict(first.grid.grid_config),
        "regions": {name: asdict(box) for name, box in first.zones.regions.items()},
        "runs": [trace.to_run() for trace in traces],
    }


def save_run_traces(traces, path):
    path = Path(path)
    data = run_payload(traces)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    return path


def validate_run_payload(payload):
    """Check logged dynamics, action IDs, quantization and continuity.

    This checks consistency with the model, not controller synthesis or success.
    """
    from .config import GridConfig, RobotConfig

    if payload.get("schema_version") != "robot-run-0.1":
        raise ValueError("Expected a robot-run-0.1 log")
    config = RobotConfig(**payload["robot_config"])
    grid_config = GridConfig(**payload["grid_config"])
    model = RealModel(config)
    grid, controls = UniformStateGrid(config, grid_config), ControlGrid(config, grid_config)
    RobotZones.from_dict(payload["regions"]).validate_workspace(config)
    if not payload.get("runs"):
        raise ValueError("No recorded runs to plot")

    def same_state(a, b):
        return all(abs(x - y) <= 1e-10 for x, y in zip(
            as_vector(a, 3, "logged state"), as_vector(b, 3, "logged state")))

    for run in payload["runs"]:
        state = as_vector(run["initial_state"], 3, "initial state")
        if not run.get("controller") or not run.get("name"):
            raise ValueError("Each run must identify its name and controller")
        for index, row in enumerate(run["steps"]):
            prefix = f"{run['name']} step {index}"
            if not same_state(state, row["x"]):
                raise ValueError(f"{prefix}: discontinuous state history")
            control = controls.p(row["sigma"])
            if as_vector(row["u"], 2, "logged control") != control:
                raise ValueError(f"{prefix}: control does not match sigma")
            computed = model.step(state, control, row["w"])
            if not same_state(computed, row["next_x"]):
                raise ValueError(f"{prefix}: logged successor does not match model.step")
            if row["xi"] != grid.q(state) or row["next_xi"] != grid.q(row["next_x"]):
                raise ValueError(f"{prefix}: logged cell does not match q(state)")
            state = as_vector(row["next_x"], 3, "logged successor")
    return payload
