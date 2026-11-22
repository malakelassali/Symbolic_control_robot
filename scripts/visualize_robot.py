"""Generate an interactive, dependency-free nominal robot path demonstration.

This waypoint follower illustrates the model; it is not a synthesized controller.
"""

import argparse
import json
from math import atan2, hypot
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from symbolic_control import (ControlGrid, RealModel, UniformStateGrid,
                              demo_config, paper_regions, wrap_angle)


def segment_touches_box(a, b, box):
    """Closed segment/closed positional box intersection (including contact)."""
    enter, leave = 0.0, 1.0
    for axis in range(2):
        delta = b[axis] - a[axis]
        if abs(delta) < 1e-14:
            if not box.lower[axis] <= a[axis] <= box.upper[axis]:
                return False
            continue
        near, far = sorted(((box.lower[axis] - a[axis]) / delta,
                            (box.upper[axis] - a[axis]) / delta))
        enter, leave = max(enter, near), min(leave, far)
        if enter > leave:
            return False
    return True


def build_demo(branch):
    config, grid_config = demo_config()
    model = RealModel(config)
    grid = UniformStateGrid(config, grid_config)
    controls = ControlGrid(config, grid_config)
    regions = paper_regions()
    routes = {
        "R1": [(1, 8), (4.5, 9), (1, 8), (1, 1), (2.5, 1)],
        "R2": [(1.2, 2), (7.8, 2), (9, 2.5), (8, 1), (2.5, 1)],
    }
    state = (0.5, 4.5, 0.0)
    history, seen = [], set()
    other = "R2" if branch == "R1" else "R1"

    def record(u=None, sigma=None):
        labels = [name for name, box in regions.items() if box.contains(state)]
        seen.update(labels)
        if "R4" in labels or other in labels or grid.q(state) == 0:
            raise RuntimeError(f"Invalid demonstration state: {state}")
        if "R3" in labels and branch not in seen:
            raise RuntimeError("R3 reached before the chosen first region")
        phase = "Complete" if "R3" in seen else (
            "Go to R3" if branch in seen else f"Go to {branch}")
        history.append({"x": list(state), "u": u, "sigma": sigma,
                        "xi": grid.q(state), "labels": labels, "phase": phase})

    record()
    for waypoint in routes[branch]:
        for _ in range(250):
            distance = hypot(waypoint[0] - state[0], waypoint[1] - state[1])
            if distance < 0.32:
                break
            error = wrap_angle(atan2(waypoint[1] - state[1],
                                    waypoint[0] - state[0]) - state[2])
            # All actions belong to the existing demo's 3 x 5 control grid.
            desired_v = controls.v_values[1] if abs(error) < 0.35 else controls.v_values[0]
            desired_omega = min(1.0, max(-1.0, error))
            sigma = min(controls.iter_control_ids(), key=lambda i:
                        (controls.p(i)[0] - desired_v) ** 2 * 10
                        + (controls.p(i)[1] - desired_omega) ** 2)
            u = controls.p(sigma)
            successor = model.step(state, u, (0.0, 0.0, 0.0))
            for forbidden in ("R4", other):
                if segment_touches_box(state, successor, regions[forbidden]):
                    raise RuntimeError(f"Demo segment touches {forbidden}")
            state = successor
            record(list(u), sigma)
        else:
            raise RuntimeError(f"Waypoint follower stalled at {waypoint}")
    if not {branch, "R3"}.issubset(seen):
        raise RuntimeError("Demo failed to complete its mission")
    return history


def payload():
    return {
        "tau": 1, "profile": "demo", "disturbance": [0, 0, 0],
        "gridSpacing": 0.5,
        "regions": {name: {"lower": list(box.lower[:2]),
                           "upper": list(box.upper[:2])}
                    for name, box in paper_regions().items()},
        "routes": {branch: build_demo(branch) for branch in ("R1", "R2")},
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path,
                        default=ROOT / "reports" / "robot-path.html")
    parser.add_argument("--fragment", action="store_true",
                        help="Emit a fragment for inline display in Codex")
    args = parser.parse_args()
    data = payload()
    template = (Path(__file__).with_name("robot_path_fragment.html")
                .read_text(encoding="utf-8"))
    fragment = template.replace("__ROBOT_DATA__", json.dumps(data, separators=(",", ":")))
    output = fragment if args.fragment else standalone(fragment)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(output, encoding="utf-8")
    for branch, states in data["routes"].items():
        print(f"{branch} -> R3: {len(states) - 1} model steps; {states[-1]['phase']}")
    print(args.output)


def standalone(fragment):
    """A local standalone wrapper with accessible, system-theme styling."""
    styles = """
    :root {color-scheme:light dark; --font-size-base:14px;
      --background:light-dark(#ffffff,#17191c); --foreground:light-dark(#20242b,#e6e8ed);
      --muted:light-dark(#eef0f3,#292d34); --muted-foreground:light-dark(#57606f,#aeb8c8);
      --border:light-dark(#d4d9e0,#414854); --primary:var(--foreground);
      --primary-foreground:var(--background); --viz-series-1:light-dark(#1764bf,#79b5ff);
      --viz-series-2:light-dark(#a36600,#efbe68); --viz-series-3:light-dark(#216d4b,#85d2a8);
      --viz-series-4:light-dark(#ab384d,#ed93a3); }
    * {box-sizing:border-box} body {margin:0; padding:24px; background:var(--background);
      color:var(--foreground); font:400 var(--font-size-base)/1.5 system-ui,sans-serif}
    main {max-width:860px;margin:auto} h2,p {margin:0} h2 {font-size:1.25rem;font-weight:500}
    .text-small {font-size:12px} .text-muted {color:var(--muted-foreground)}
    .tabular-nums {font-variant-numeric:tabular-nums}
    .viz-row,.viz-controls {display:flex;align-items:center;gap:12px;flex-wrap:wrap}
    .btn,.form-select {font:inherit;border:1px solid var(--border);border-radius:6px;
      background:var(--background);color:var(--foreground);padding:7px 12px}
    .btn {cursor:pointer} .btn-primary {background:var(--primary);color:var(--primary-foreground)}
    .form-range {width:100%;accent-color:var(--viz-series-1)}
    .form-check {display:inline-flex;align-items:center;gap:6px}
    .form-label {display:grid;gap:4px} button:disabled {opacity:.45;cursor:default}
    .sr-only {position:absolute;width:1px;height:1px;padding:0;overflow:hidden;clip:rect(0,0,0,0)}
    @media (pointer:coarse) {.btn,.form-select,.form-check {min-height:44px}}
    """
    return ("<!doctype html><html lang='en'><head><meta charset='utf-8'>"
            "<meta name='viewport' content='width=device-width, initial-scale=1'>"
            "<title>Robot path simulation</title><style>" + styles
            + "</style></head><body><main>" + fragment + "</main></body></html>")


if __name__ == "__main__":
    main()
