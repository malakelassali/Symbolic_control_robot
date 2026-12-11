"""Synthesize a mission policy, execute it, and plot its actual trajectories."""

import argparse
from functools import lru_cache
import json
from pathlib import Path
import sys
from time import perf_counter

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "src"))

from examples.transition_examples import make_robot
from symbolic_control import Box, RobotZones, RobotRunTrace, save_run_traces, reachable_set
from symbolic_control.zones import ZONE_NAMES, ZONE_ROLES


def prompt_zones(config):
    """Read four rectangles; retry invalid entries before any expensive work."""
    print("Enter four rectangles as xmin ymin xmax ymax (meters).")
    print("Visit R1 or R2 exclusively, then R3; avoid R4. Zones cannot overlap or touch.")
    regions = {}
    workspace = Box(config.state_lower[:2], config.state_upper[:2])
    for name in ZONE_NAMES:
        while True:
            try:
                values = input(f"{name} ({ZONE_ROLES[name]}): ").replace(",", " ").split()
                if len(values) != 4:
                    raise ValueError("Enter exactly four numbers: xmin ymin xmax ymax")
                xmin, ymin, xmax, ymax = map(float, values)
                box = Box((xmin, ymin), (xmax, ymax))
                if xmin >= xmax or ymin >= ymax:
                    raise ValueError("xmin < xmax and ymin < ymax are required")
                if not box.is_subset_of(workspace):
                    raise ValueError("Zone must lie inside the robot workspace")
                for other, previous in regions.items():
                    if box.intersects(previous):
                        raise ValueError(f"Zone must not overlap or touch {other}")
            except ValueError as exc:
                print(f"Invalid {name}: {exc}. Try again.")
                continue
            except EOFError as exc:
                raise ValueError("Zone input ended early; supply all four zones or use --zones FILE") from exc
            regions[name] = box
            break
    return RobotZones(regions)


def simulate_policy(policy, initial_state, *, rng=None, max_steps=500, name="nominal", certificate=None):
    trace = RobotRunTrace(policy.model, policy.grid, policy.controls, initial_state,
                          name=name, controller="synthesized universal-successor rank policy", zones=policy.zones)
    xi = policy.grid.q(trace.state)
    phase = policy.observe(xi, policy.initial_phase(xi), trace.state)
    for _ in range(max_steps):
        if phase == policy.complete_phase:
            trace.termination = {"reason":"mission_complete", "phase":phase}
            return trace
        xi = policy.grid.q(trace.state)
        indices = policy.grid.id_to_indices(xi)
        rank = int(policy.ranks[phase][indices])
        if rank < 0:
            raise ValueError(f"Initial/current state is outside the winning set: xi={xi}, phase={phase}")
        sigma = policy.action(xi, phase)
        if certificate is not None:
            worst_rank = certificate(xi, sigma, phase)
        else:
            worst_rank = None
        config = policy.model.config
        w = ((0., 0., 0.) if rng is None else
             tuple(rng.uniform(config.disturbance_lower, config.disturbance_upper)))
        trace.step(sigma, w)
        next_phase = policy.observe(policy.grid.q(trace.state), phase, trace.state)
        trace.steps[-1].update({"phase":phase, "next_phase":next_phase,
                               "rank":rank, "successor_max_rank":worst_rank})
        phase = next_phase
    raise RuntimeError(f"{name}: mission did not complete within {max_steps} steps")


def policy_certificate(policy):
    """Independently check every used action through the original scalar API."""
    @lru_cache(maxsize=None)
    def verify(xi, sigma, phase):
        enclosure = reachable_set(xi, sigma, policy.grid, policy.controls, policy.model, method="control")
        successors = {s for box in enclosure.boxes for s in policy.grid.iter_intersecting_cells(box)}
        if enclosure.outside_possible:
            successors.add(0)
        if not successors or 0 in successors:
            raise RuntimeError("Policy action has an empty successor set or permits exit")
        source_rank = int(policy.ranks[phase][policy.grid.id_to_indices(xi)])
        if hasattr(policy, "successor_ranks"):
            ranks = [rank for s in successors for rank in policy.successor_ranks(s, phase)]
        else:
            ranks = [int(policy.ranks[phase][policy.grid.id_to_indices(s)]) for s in successors]
        if ranks and (min(ranks) < 0 or max(ranks) >= source_rank):
            raise RuntimeError("Policy action fails the original universal-successor progress check")
        return max(ranks, default=0)
    return verify


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", choices=("paper", "demo"), default="paper")
    parser.add_argument("--initial", type=float, nargs=3, default=(.5, 4.5, 0), metavar=("X", "Y", "THETA"))
    parser.add_argument("--branch", choices=("auto", "R1", "R2"), default="auto")
    parser.add_argument("--runs", type=int, default=50, help="Number of actual disturbed runs")
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--rebuild", action="store_true")
    parser.add_argument("--show", action="store_true")
    parser.add_argument("--output-dir", type=Path, default=ROOT / "reports")
    parser.add_argument("--cache-dir", type=Path,
                        help="Reuse policy files here while saving each run's outputs separately")
    zone_input = parser.add_mutually_exclusive_group()
    zone_input.add_argument("--zones", "--zones-file", dest="zones_file", type=Path,
                            help="JSON file defining exactly R1, R2, R3 and R4 rectangles")
    zone_input.add_argument("--interactive-zones", action="store_true",
                            help="Prompt for the bounds of all four zones")
    parser.add_argument("--validate-only", action="store_true",
                        help="Validate zones/start, save robot-zones.json and exit without synthesis")
    args = parser.parse_args(argv)
    if args.runs < 0:
        parser.error("--runs must be nonnegative")
    model, grid, controls = make_robot(args.profile)
    try:
        zones = (RobotZones.load(args.zones_file) if args.zones_file else
                 prompt_zones(model.config) if args.interactive_zones else RobotZones.default())
        zones.validate_grid(grid)
        zones.validate_initial_state(grid, args.initial, args.branch)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    args.output_dir.mkdir(parents=True, exist_ok=True)
    zones_path = args.output_dir / "robot-zones.json"
    zones_path.write_text(json.dumps(zones.to_dict(), indent=2) + "\n", encoding="utf-8")
    print(f"Validated four zones: {zones_path}", flush=True)
    if args.validate_only:
        print("Geometry and grid checks passed. Mission reachability has not been computed.")
        return
    try:
        import numpy as np
        from symbolic_control.mission_synthesis import load_policy, synthesize_mission
    except ImportError as exc:
        raise SystemExit('Install simulation dependencies: python -m pip install -e ".[simulation]"') from exc
    suffix = "-feedback" if args.branch == "auto" else ""
    cache_dir = args.cache_dir if args.cache_dir is not None else args.output_dir
    cache = cache_dir / f"robot-policy-{args.profile}-{args.branch}{suffix}-{zones.fingerprint}.npz"
    start = perf_counter()
    policy = None
    if cache.exists() and not args.rebuild:
        print(f"Loading previously computed policy: {cache}", flush=True)
        try:
            policy = load_policy(cache, model, grid, controls, args.branch, zones=zones)
        except ValueError:
            print("Cached policy is incompatible with the current mission/configuration; recomputing.", flush=True)
    if policy is None:
        print(f"Computing transitions and mission policy: {grid.n_cells:,} cells, {controls.n_controls} actions", flush=True)
        def progress(stage, iteration, count, total):
            if iteration == 1 or iteration % 5 == 0 or count == 0:
                print(f"  {stage}: layer {iteration}, added {count:,}, winning {total:,}", flush=True)
        policy = synthesize_mission(model, grid, controls, branch=args.branch, progress=progress, zones=zones)
        policy.save(cache)
    synthesis_seconds = perf_counter()-start
    xi = grid.q(args.initial)
    try:
        phase = policy.observe(xi, policy.initial_phase(xi), args.initial)
    except ValueError as exc:
        raise SystemExit(f"{exc}. No winning run exists from this start on the selected grid.") from exc
    if phase != policy.complete_phase and policy.ranks[phase][grid.id_to_indices(xi)] < 0:
        raise SystemExit("This initial state is not winning on the selected grid. No path has been fabricated.")
    certificate = policy_certificate(policy)
    traces = [simulate_policy(policy, args.initial, certificate=certificate)]
    print(f"Nominal mission complete: {len(traces[0].steps)} actual model steps", flush=True)
    rng = np.random.default_rng(args.seed)
    for run in range(args.runs):
        trace = simulate_policy(policy, args.initial, rng=rng, name=f"disturbed-{run+1}", certificate=certificate)
        traces.append(trace)
    log_path = save_run_traces(traces, args.output_dir / "robot-run.json")
    summary = {
        "profile":args.profile, "initial_state":args.initial, "branch":args.branch,
        "mission":"exclusive",
        "zones":zones.to_dict(), "zones_fingerprint":zones.fingerprint,
        "policy_file":str(cache), "policy_metadata":policy.metadata(),
        "synthesis_or_load_seconds":synthesis_seconds,
        "winning_states_by_phase":[int((r>=0).sum()) for r in policy.ranks],
        "nominal_steps":len(traces[0].steps), "disturbed_runs":args.runs,
        "completed_runs":len(traces), "seed":args.seed,
        "sampling":"independent uniform disturbances within configured bounds",
        "checked_actions":certificate.cache_info().currsize,
        "numerically_certified":False,
        "safety_scope":"discrete sample states and finite mission prefix",
    }
    logged = json.loads(log_path.read_text(encoding="utf8"))
    # Report what happened, rather than assigning a desired destination to runs.
    regions = zones.regions
    first_visits = {"R1":0, "R2":0}
    for run in logged["runs"]:
        run["first_region"] = None
        points = [run["initial_state"], *[row["next_x"] for row in run["steps"]]]
        for index, point in enumerate(points):
            found = next((name for name in ("R1", "R2") if regions[name].contains(point)), None)
            if found:
                run["first_region"] = found
                run["first_region_step"] = index
                if run["name"] != "nominal":
                    first_visits[found] += 1
                break
    summary["disturbed_first_visits"] = first_visits
    summary["action_selection"] = "deterministic feedback; randomness only in disturbances"
    logged["experiment"] = summary
    log_path.write_text(json.dumps(logged, indent=2, allow_nan=False)+"\n", encoding="utf8")
    (args.output_dir / "robot-synthesis.json").write_text(json.dumps(summary, indent=2)+"\n", encoding="utf8")
    from scripts.plot_robot_computation import plot_runs
    image = plot_runs(logged,
                      args.output_dir / "robot-trajectories.png", show=args.show)
    print(f"Completed: nominal + {args.runs} disturbed runs; scalar-checked {summary['checked_actions']} used actions")
    print(f"Observed first visits in disturbed runs: R1={first_visits['R1']}, R2={first_visits['R2']} (no assigned split)")
    print(f"Plot: {image}\nActual run data: {log_path}\nPolicy: {cache}")


if __name__ == "__main__":
    main()
