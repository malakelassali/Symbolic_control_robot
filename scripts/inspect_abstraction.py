"""Inspect selected abstraction pairs and optionally export a small JSON abstraction export."""

import argparse
from dataclasses import asdict
import json
from math import pi
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from examples.transition_examples import make_robot, robot_successors
from symbolic_control import __version__, paper_regions, reachable_set, region_relations
from symbolic_control.overapproximation import NUMERICAL_PADDING


def handoff_payload(profile: str = "demo") -> dict:
    model, grid, controls = make_robot(profile)
    samples = [
        ("ordinary", (1.25, 1.25, 0.0), 7),
        ("angular_wraparound", (2.25, 2.25, pi - 0.01), 12),
        ("workspace_exit", (9.95, 5.0, 0.0), 12),
    ]
    records = []
    for name, point, sigma in samples:
        xi = grid.q(point)
        enclosure = reachable_set(xi, sigma, grid, controls, model)
        relations = region_relations(grid.cell_bounds(xi))
        records.append({
            "case": name, "source_point": point, "xi": xi, "sigma": sigma,
            "cell": asdict(grid.cell_bounds(xi)), "u": controls.p(sigma),
            "reachable_boxes": [asdict(box) for box in enclosure.boxes],
            "outside_possible": enclosure.outside_possible,
            "candidate_successors": sorted(robot_successors(
                xi, sigma, grid=grid, controls=controls, model=model)),
            "region_info": {key: sorted(value) for key, value in relations.items()},
        })
    return {
        "schema_version": "robot-abstraction-0.1",
        "package_version": __version__, "model": "unicycle_discrete_v1", "profile": profile,
        "complete_transition_table": False,
        "description": "Three illustrative pairs. Query the Python API for other pairs.",
        "robot_config": asdict(model.config), "grid_config": asdict(grid.grid_config),
        "n_cells": grid.n_cells, "n_states_including_outside": grid.n_states,
        "n_controls": controls.n_controls,
        "controls": [controls.p(sigma) for sigma in controls.iter_control_ids()],
        "outside_state": 0, "angle_convention": "[-pi, pi), with closed box seam aliases",
        "state_id_formula": "1 + ((ix * Ny + iy) * Ntheta + itheta)",
        "control_id_formula": "iv * Nomega + iomega",
        "enclosure_method": "control_specific_bounded_jacobian",
        "numerics": {"certified": False, "padding_factor": NUMERICAL_PADDING,
                     "policy": "ordinary floats, scale-dependent padding and nextafter"},
        "regions": {name: asdict(box) for name, box in paper_regions().items()},
        "records": records,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", choices=("demo", "paper"), default="demo")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--plot", type=Path, help="Plot this exact computation to an image")
    parser.add_argument("--show", action="store_true", help="Also open the plot window")
    args = parser.parse_args()
    if args.show and args.plot is None:
        parser.error("--show requires --plot PATH")
    payload = handoff_payload(args.profile)
    if args.output is not None:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(payload, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    if args.plot is not None:
        from scripts.plot_robot_computation import plot_handoff
        plot_handoff(payload, args.plot, show=args.show)
    print(json.dumps({
        "profile": payload["profile"], "interior_cells": payload["n_cells"],
        "states_including_outside": payload["n_states_including_outside"],
        "controls": payload["n_controls"],
        "computed_pairs": len(payload["records"]),
        "cases": [{"case": record["case"], "xi": record["xi"], "sigma": record["sigma"],
                   "boxes": len(record["reachable_boxes"]),
                   "outside_possible": record["outside_possible"],
                   "successor_count": len(record["candidate_successors"])}
                  for record in payload["records"]],
        "output": str(args.output) if args.output is not None else None,
        "plot": str(args.plot) if args.plot is not None else None,
    }, indent=2))


if __name__ == "__main__":
    main()
