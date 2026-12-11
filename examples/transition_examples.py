"""A tiny transition adapter for G2; no predecessor or synthesis is implemented.

Run from the checkout: python examples/transition_examples.py --model toy
"""

import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from symbolic_control import (OUTSIDE_STATE, ControlGrid, UniformStateGrid,
                              RealModel, demo_config, paper_config, reachable_set)


def load_toy_model() -> dict:
    return json.loads(Path(__file__).with_name("toy_model.json").read_text(encoding="utf-8"))


def toy_successors(xi: int, sigma: int, fixture: dict | None = None) -> frozenset[int]:
    fixture = load_toy_model() if fixture is None else fixture
    if type(xi) is not int or xi not in fixture["states"]:
        raise ValueError("Invalid toy state ID")
    if type(sigma) is not int or sigma not in fixture["controls"]:
        raise ValueError("Invalid toy control ID")
    return frozenset(fixture["transitions"][str(xi)][str(sigma)])


def make_robot(profile: str = "demo"):
    if profile not in ("demo", "paper"):
        raise ValueError("Profile must be 'demo' or 'paper'")
    robot_cfg, grid_cfg = (demo_config if profile == "demo" else paper_config)()
    return (RealModel(robot_cfg), UniformStateGrid(robot_cfg, grid_cfg),
            ControlGrid(robot_cfg, grid_cfg))


def robot_successors(xi: int, sigma: int, *, grid: UniformStateGrid,
                     controls: ControlGrid, model: RealModel) -> frozenset[int]:
    """Illustrate how symbolic can turn abstraction's Y into a successor set.

    This computes one pair on demand; it does not build/store a full graph.
    """
    controls.p(sigma)  # Validate the control ID even for the outside state.
    if type(xi) is not int:
        raise ValueError("State ID must be an integer")
    if xi == OUTSIDE_STATE:
        return frozenset((OUTSIDE_STATE,))
    enclosure = reachable_set(xi, sigma, grid, controls, model)
    successors = {successor for box in enclosure.boxes
                  for successor in grid.iter_intersecting_cells(box)}
    if enclosure.outside_possible:
        successors.add(OUTSIDE_STATE)
    return frozenset(successors)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", choices=("toy", "robot"), default="toy")
    parser.add_argument("--profile", choices=("demo", "paper"), default="demo")
    parser.add_argument("--state", type=int, default=1)
    parser.add_argument("--control", type=int, default=0)
    args = parser.parse_args()
    if args.model == "toy":
        result = toy_successors(args.state, args.control)
    else:
        model, grid, controls = make_robot(args.profile)
        result = robot_successors(args.state, args.control, grid=grid, controls=controls, model=model)
    print(json.dumps({"model": args.model, "state": args.state, "control": args.control,
                      "successors": sorted(result)}, indent=2))


if __name__ == "__main__":
    main()
