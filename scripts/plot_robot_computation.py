"""Plot actual abstraction outputs or recorded runs; never invent trajectories.

With no --input, run the existing three-pair computation and plot that result.
With --input, plot the saved values without rerunning a controller or sampling.
"""

import argparse
from dataclasses import asdict
import json
from math import pi
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "src"))

from symbolic_control import GridConfig, RobotConfig, UniformStateGrid
from symbolic_control.run_trace import validate_run_payload


REGION_COLORS = {"R1": "#e9a5a5", "R2": "#a7d9aa", "R3": "#b2b0e5", "R4": "#e6df8c"}


def plotting(show):
    try:
        import matplotlib
        if not show:
            matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        return plt
    except ImportError as exc:
        raise SystemExit("Plotting needs matplotlib: python -m pip install -e \".[plots]\"") from exc


def regions_on(ax, regions, bounds):
    from matplotlib.patches import Rectangle
    for name, box in regions.items():
        lo, hi = box["lower"], box["upper"]
        ax.add_patch(Rectangle(lo[:2], hi[0]-lo[0], hi[1]-lo[1],
                               facecolor=REGION_COLORS.get(name, "#dddddd"),
                               edgecolor="0.5", alpha=.35, linewidth=.9, zorder=0))
        if bounds[0] <= (lo[0]+hi[0])/2 <= bounds[1] and bounds[2] <= (lo[1]+hi[1])/2 <= bounds[3]:
            ax.text((lo[0]+hi[0])/2, (lo[1]+hi[1])/2, name, ha="center", va="center",
                    fontsize=10, weight="bold", zorder=8)
    ax.set_xlim(bounds[:2]); ax.set_ylim(bounds[2:])
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
    ax.grid(True, linestyle="--", linewidth=.5, alpha=.35)
    ax.set_axisbelow(True)


def plot_handoff(payload, output, *, show=False):
    """Draw the actual stored cell, Y boxes and g(xi,sigma) values."""
    plt = plotting(show)
    from matplotlib.patches import Rectangle, Patch
    config, grid_config = RobotConfig(**payload["robot_config"]), GridConfig(**payload["grid_config"])
    grid = UniformStateGrid(config, grid_config)
    records = payload["records"]
    if len(records) != 3:
        raise ValueError("This overview expects the three-pair handoff computation")
    fig = plt.figure(figsize=(12, 10))
    panels = fig.add_gridspec(2, 2, left=.07, right=.98, bottom=.13, top=.88,
                             hspace=.55, wspace=.3)
    overview_group = panels[0, 0].subgridspec(2, 1, height_ratios=[5, 1], hspace=.65)
    overview = fig.add_subplot(overview_group[0])
    regions_on(overview, payload["regions"], [0, 10, 0, 10])
    overview.set_title("Workspace and the 3 computed source points")
    for index, record in enumerate(records, 1):
        x, y, _ = record["source_point"]
        overview.plot(x, y, "*", color="#123b79", markersize=10)
        overview.annotate(str(index), (x, y), xytext=(-12, 9), textcoords="offset points")
    note = fig.add_subplot(overview_group[1])
    note.set_axis_off()
    note.text(.5, .5, "Separate one-step queries\nNo mission trajectory computed",
              transform=note.transAxes, fontsize=10, ha="center", va="center")
    for number, (slot, record) in enumerate(zip((panels[0, 1], panels[1, 0], panels[1, 1]), records), 1):
        group = slot.subgridspec(2, 1, height_ratios=[5, 1], hspace=.65)
        ax, angle_ax = fig.add_subplot(group[0]), fig.add_subplot(group[1])
        boxes = [record["cell"], *record["reachable_boxes"]]
        cells = [grid.cell_bounds(xi) for xi in record["candidate_successors"] if xi != 0]
        all_boxes = boxes + [asdict(cell) for cell in cells]
        xlo, xhi = min(b["lower"][0] for b in all_boxes), max(b["upper"][0] for b in all_boxes)
        ylo, yhi = min(b["lower"][1] for b in all_boxes), max(b["upper"][1] for b in all_boxes)
        radius = max(xhi-xlo, yhi-ylo, .6)*.65
        cx, cy = (xlo+xhi)/2, (ylo+yhi)/2
        regions_on(ax, payload["regions"], [cx-radius, cx+radius, cy-radius, cy+radius])
        xy_seen = set()
        for cell in cells:
            key = cell.lower[:2] + cell.upper[:2]
            if key in xy_seen:
                continue
            xy_seen.add(key)
            ax.add_patch(Rectangle(cell.lower[:2], cell.upper[0]-cell.lower[0],
                                   cell.upper[1]-cell.lower[1], facecolor="#a8bddc",
                                   edgecolor="#6a83a5", linewidth=.5, alpha=.35, zorder=1))
        # Angular seam splitting can yield boxes with identical x-y projections.
        projected = set()
        for box in record["reachable_boxes"]:
            key = tuple(box["lower"][:2] + box["upper"][:2])
            if key in projected:
                continue
            projected.add(key)
            lo, hi = box["lower"], box["upper"]
            ax.add_patch(Rectangle(lo[:2], hi[0]-lo[0], hi[1]-lo[1], fill=False,
                                   edgecolor="#ce7700", linewidth=2, zorder=4))
        cell = record["cell"]
        lo, hi = cell["lower"], cell["upper"]
        ax.add_patch(Rectangle(lo[:2], hi[0]-lo[0], hi[1]-lo[1], facecolor="#65b7c5",
                               edgecolor="#006579", linewidth=1.6, alpha=.65, zorder=3))
        x, y, theta = record["source_point"]
        ax.plot(x, y, "*", color="#123b79", markersize=10, zorder=7)
        # Draw actual workspace edges even when the enclosure extends outside.
        if xlo < 0 or xhi > 10 or ylo < 0 or yhi > 10:
            ax.add_patch(Rectangle((0, 0), 10, 10, fill=False, edgecolor="#a62836",
                                   linewidth=1.5, linestyle="--", zorder=6))
        label = record["case"].replace("_", " ")
        ax.set_title(f"{number}. {label}\nxi={record['xi']}, sigma={record['sigma']}, u={record['u']}", fontsize=10)
        ax.text(.02, .02, f"{len(record['candidate_successors'])} successor IDs / {len(xy_seen)} x-y cells\n"
                f"Outside possible: {record['outside_possible']}", transform=ax.transAxes,
                fontsize=8, bbox={"facecolor":"white", "alpha":.85, "edgecolor":"none"}, zorder=9)
        angle_ax.hlines(1, lo[2], hi[2], color="#006579", linewidth=5)
        for box in record["reachable_boxes"]:
            angle_ax.hlines(0, box["lower"][2], box["upper"][2], color="#ce7700", linewidth=5)
        angle_ax.set(xlim=(-pi-.06, pi+.06), ylim=(-.6, 1.6), yticks=[0, 1],
                     yticklabels=["Y", "Cell"], xticks=[-pi, 0, pi],
                     xticklabels=["−π", "0", "π"], xlabel="Heading intervals (rad)")
        angle_ax.tick_params(labelsize=8)
        for spine in ("top", "right", "left"):
            angle_ax.spines[spine].set_visible(False)
    fig.suptitle(f"Computed one-step abstraction · {payload['profile']} profile", fontsize=15)
    fig.legend(handles=[Patch(facecolor="#65b7c5", label="Source cell"),
                        Patch(facecolor="none", edgecolor="#ce7700", label="Computed enclosure Y"),
                        Patch(facecolor="#a8bddc", label="Candidate successor cells (x-y projection)")],
               loc="lower center", bbox_to_anchor=(.5, .025), ncols=3, fontsize=9)
    return finish(fig, output, plt, show)


def plot_runs(payload, output, *, show=False):
    """Plot only recorded states; no simulated paths are added at plot time."""
    validate_run_payload(payload)
    plt = plotting(show)
    groups = {"Nominal": [], "Disturbed": []}
    for run in payload["runs"]:
        disturbed = any(any(value != 0 for value in step["w"]) for step in run["steps"])
        groups["Disturbed" if disturbed else "Nominal"].append(run)
    groups = {key: runs for key, runs in groups.items() if runs}
    fig, axes = plt.subplots(1, len(groups), figsize=(6*len(groups), 6),
                             layout="constrained", squeeze=False)
    for ax, (kind, runs) in zip(axes[0], groups.items()):
        points = [point for run in runs for point in
                  [run["initial_state"], *[step["next_x"] for step in run["steps"]]]]
        cfg = payload["robot_config"]
        bounds = [min(cfg["state_lower"][0], min(p[0] for p in points)),
                  max(cfg["state_upper"][0], max(p[0] for p in points)),
                  min(cfg["state_lower"][1], min(p[1] for p in points)),
                  max(cfg["state_upper"][1], max(p[1] for p in points))]
        regions_on(ax, payload["regions"], bounds)
        for number, run in enumerate(runs):
            path = [run["initial_state"], *[step["next_x"] for step in run["steps"]]]
            xs, ys = [x[0] for x in path], [x[1] for x in path]
            ax.plot(xs, ys, color="#314cc6", alpha=max(.12, min(1, 4/len(runs))),
                    linewidth=1, marker="." if len(runs)==1 else None,
                    markersize=3, label=f"Recorded trajectories ({len(runs)})" if number==0 else None)
            ax.plot(xs[0], ys[0], "*", color="#127329", markersize=10,
                    label="Start" if number==0 else None, zorder=5)
            ax.plot(xs[-1], ys[-1], "X", color="#c33232", markersize=7,
                    label="End" if number==0 else None, zorder=5)
        title = f"{kind} recorded runs ({len(runs)})" if len(runs)>1 else (
            f"{kind} recorded trajectory: {len(runs[0]['steps'])} steps")
        ax.set_title(title)
        ax.legend(loc="upper right", fontsize=8)
    fig.suptitle("Actual recorded states · lines connect discrete samples", fontsize=13)
    return finish(fig, output, plt, show)


def finish(fig, output, plt, show):
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=170)
    if show:
        plt.show()
    plt.close(fig)
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, help="Saved handoff or recorded-run JSON")
    parser.add_argument("--profile", choices=("demo", "paper"), default="demo")
    parser.add_argument("--output", type=Path, default=ROOT / "reports" / "robot-computation.png")
    parser.add_argument("--show", action="store_true", help="Also open the Matplotlib figure")
    args = parser.parse_args()
    if args.output.suffix.lower() not in (".png", ".pdf", ".svg"):
        parser.error("Figure output must have a .png, .pdf or .svg extension")
    if args.input:
        payload = json.loads(args.input.read_text(encoding="utf-8"))
    else:
        from scripts.inspect_abstraction import handoff_payload
        payload = handoff_payload(args.profile)
    schema = payload.get("schema_version")
    if schema == "robot-abstraction-0.1":
        plot_handoff(payload, args.output, show=args.show)
    elif schema == "robot-run-0.1":
        plot_runs(payload, args.output, show=args.show)
    else:
        parser.error("Input must be an actual handoff result or robot-run-0.1 log")
    # Preserve precisely the input behind this figure for later inspection.
    data_path = args.output.with_suffix(".json")
    data_path.write_text(json.dumps(payload, indent=2, allow_nan=False)+"\n", encoding="utf-8")
    print(f"Figure: {args.output}\nExact plotted data: {data_path}")


if __name__ == "__main__":
    main()
