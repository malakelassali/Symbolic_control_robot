"""Labeled toy data and robot region predicates for mission's own automaton."""

import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from examples.transition_examples import load_toy_model, make_robot, toy_successors
from symbolic_control import OUTSIDE_STATE, region_relations


def toy_label(xi: int, fixture: dict | None = None) -> str:
    fixture = load_toy_model() if fixture is None else fixture
    if type(xi) is not int or xi not in fixture["states"]:
        raise ValueError("Invalid toy state ID")
    return fixture["labels"][str(xi)]


def robot_region_info(xi: int, grid) -> dict:
    if type(xi) is not int:
        raise ValueError("State ID must be an integer")
    if xi == OUTSIDE_STATE:
        return {"outside": True, "contained_in": frozenset(), "intersects": frozenset()}
    return {"outside": False, **region_relations(grid.cell_bounds(xi))}


def main() -> None:
    fixture = load_toy_model()
    _, grid, _ = make_robot()
    target_cell = grid.q((4.5, 9.0, 0.0))
    info = robot_region_info(target_cell, grid)
    print(json.dumps({
        "toy_initial_states": fixture["initial_states"],
        "toy_labels": {str(xi): toy_label(xi, fixture) for xi in fixture["states"]},
        "toy_successors_from_1_control_0": sorted(toy_successors(1, 0, fixture)),
        "robot_example": {"cell": target_cell, "outside": info["outside"],
                          "contained_in": sorted(info["contained_in"]),
                          "intersects": sorted(info["intersects"])},
    }, indent=2))


if __name__ == "__main__":
    main()
