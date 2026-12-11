# Group 1 starter, version 0.1

This first handoff gives Groups 2 and 3 working data and interfaces for the robot project while Group 1 continues development. It implements the paper's three-state discrete unicycle, state/control grids, one-step growth-bound enclosures, periodic headings, and the region geometry.

It also provides a small labeled artificial graph for testing the other groups' algorithms. An optional integration now adds robust finite-mission synthesis and real closed-loop trajectory plots.

## Run the actual controller and draw its path

### Browser interface

On Windows, double-click **`Start Robot UI.cmd`** in the project folder. It finds your Python installation and opens the interface in your default browser. Keep its terminal window open while using the app; press Ctrl+C there to stop it. Alternatively:

```shell
python scripts/robot_ui.py
```

The local address is `http://127.0.0.1:8765`. Use `--port 8766` if that port is already in use, or `--no-browser` to start without opening a tab. Install the existing simulation dependencies first if needed: `python -m pip install -e ".[simulation]"`. The interface itself uses only Python's standard library and ordinary HTML/CSS/JavaScript; it needs no Node server, cloud account or additional packages.

Open the local HTTP address after starting the launcher. Pasting the filesystem path to `scripts/robot_ui_assets/index.html` into a browser does not start Python or the controller. Directly opening that file displays startup instructions instead of an inactive editor.

1. Enter x/y minimum and maximum bounds for R1, R2, R3 and R4. The workspace preview updates immediately. You can also import/export a zone JSON file or reset the paper layout.
2. Set the initial position and heading (radians), or click **Pick start on map** to place the position. Choose either first destination or force R1/R2. Set 0–100 disturbed runs and a reproducible random seed.
3. Click **Compute & visualize**. Progress and elapsed time appear while the actual controller is synthesized. Cancellation stops the worker process; the form and map stay responsive.
4. View the same nominal-versus-disturbed trajectory plot as the command-line tool, with completion counts, nominal steps and independent action-check counts. Save the plot or download the actual run JSON.

Invalid geometry is rejected before computation. A valid layout may still have no winning controller from the chosen start; the app reports that outcome. Editing inputs hides the previous plot so results cannot be confused with the new geometry. Refreshing the page reconnects to an active run or restores the latest matching result while the server is still running.

Only one computation runs at a time. UI runs use the full paper grid, share checked policy caches in `reports/ui/policies/`, and save each experiment separately under `reports/ui/jobs/<id>/`. The last 20 jobs remain available through the interface during a server session; files remain on disk. A 15-minute timeout stops unusually long computations. All data and computation stay local; the server listens only on `127.0.0.1`.

### Command line

```shell
python scripts/run_robot.py --show
```

This computes a policy on the paper's `100 x 100 x 30` state grid, runs the real unicycle dynamics under that policy from `(0.5, 4.5, 0)`, and draws the recorded nominal trajectory alongside 50 actual disturbed runs. No waypoints are supplied. The mission is to visit R1 or R2 exclusively, then R3, avoiding R4. The default feedback controller starts with neither region visited and has **no assigned first region**. Its actions depend on the current measured cell and mission memory; the actual first visit to R1 or R2 updates that memory. `--initial X Y THETA` changes the start (heading in radians). `--branch R1` or `--branch R2` is an optional, explicitly forced destination; omit it for ordinary feedback runs.

The first run computes the policy; subsequent runs reuse a configuration-checked cache. Use `--rebuild` to recompute it. `--runs 0` requests only the nominal simulation; `--seed 7` makes the uniform disturbance experiments reproducible. If the initial state is not winning, the script stops instead of drawing an invented path. Use the paper profile for this example; the coarse demo grid may have no winning path.

All 50 trials use the same deterministic controller and initial state. **Only disturbances are random**: the program does not randomly assign regions, change initial states, or enforce a split between outcomes. Small disturbances can still lead every run to the same first region. The console and saved summary report observed R1/R2 counts, and each run records its actual first region and arrival step.

Outputs in `reports/`:

- `robot-trajectories.png`: actual nominal and disturbed paths.
- `robot-run.json`: every state, cell ID, applied control, disturbance, mission phase and progress rank, plus experiment metadata.
- `robot-policy-paper-auto-feedback-<zone-fingerprint>.npz`: the computed feedback policy and rank arrays, keyed by zone geometry.
- `robot-zones.json`: the four rectangles used for this run, reusable as input.
- `robot-synthesis.json`: configuration, winning-set counts, timings and run summary.

The optional dependencies are NumPy and Matplotlib: `python -m pip install -e ".[simulation]"`. The initial full-resolution synthesis takes roughly a minute on this machine. Windows PowerShell, from any folder:

```powershell
& "$env:LOCALAPPDATA\Programs\Python\Python312\python.exe" "$env:USERPROFILE\OneDrive-UM6P\Documents\ChatGPT\Symbolic control\scripts\run_robot.py" --show
```

Synthesis uses a control-specific bounded-Jacobian enclosure (`method="control"`, with `abs(v)` in the heading-to-position terms). The core handoff's default global bound remains available. Each selected action has nonempty successors that either decrease the current mode's rank or enter a winning continuation mode after a goal observation. The first-region visit uses measured-state membership; ambiguous boundary cells are checked against every possible resulting memory state during synthesis. Later stage goals use whole-cell containment; any forbidden-region intersection rejects a cell. A summed-volume implementation evaluates the successor condition without storing the full transition graph. Every distinct action actually used in the runs is independently checked through the scalar reachable-set/grid API.

This is a floating-point prototype, not a numerically certified implementation. Its safety/progress argument concerns the sampled discrete model and the finite mission prefix. The figure joins recorded samples with straight segments; it does not establish physical footprint or between-sample safety. The 50 experiments are repeatable tests, not the proof of robustness.

### Choose your own four zones

Enter the four rectangles interactively:

```shell
python scripts/run_robot.py --interactive-zones --show
```

Each prompt accepts `xmin ymin xmax ymax` in meters (commas also work). Exactly four zones are supported: **R1** and **R2** are alternative first destinations, **R3** is the final goal, and **R4** is forbidden. The mission remains: visit either R1 or R2 exclusively, then R3, while avoiding R4. All zones allow every heading.

For repeatable experiments, copy and edit `examples/robot_zones.json`, then run:

```shell
python scripts/run_robot.py --zones examples/robot_zones.json --show
```

The JSON contains exactly these four keys, each with lower `[xmin, ymin]` and upper `[xmax, ymax]` bounds:

```json
{
  "R1": {"lower": [4.0, 8.5], "upper": [5.0, 9.5]},
  "R2": {"lower": [8.5, 2.0], "upper": [9.5, 3.0]},
  "R3": {"lower": [2.0, 0.5], "upper": [3.0, 1.5]},
  "R4": {"lower": [3.0, 3.0], "upper": [7.0, 7.0]}
}
```

Coordinates must be finite, rectangles must have positive width/height and lie inside `[0,10] x [0,10]`, and zones must not overlap or touch. Shared edges are rejected because the zones are closed and their mission roles would be ambiguous. Each goal must contain at least one whole positional grid cell; enlarge a small goal or select a finer grid if this check fails. The initial state must be inside the workspace and its cell must not intersect R4 (or the excluded first region when forcing a branch). Geometry checks alone do not establish a winning controller.

Validate and save the chosen geometry without computing a policy:

```shell
python scripts/run_robot.py --zones examples/robot_zones.json --validate-only
```

Omitting both input options uses the original paper zones. The supplied zones are used consistently for synthesis, actual region observations, first-visit counts, saved logs and trajectory plots. The separate illustrative waypoint demo still uses its original paper layout.

Each geometry gets its own policy cache, so switching between layouts can reuse their saved policies. Cache metadata also checks the full zone coordinates, physical configuration, grid and mission mode. Older policy schemas are rebuilt. `--branch R1` or `--branch R2` computes only that branch's two reachability stages; feedback synthesis reuses fixed continuation masks between iterations. Empty ordinary reachability targets return immediately, without querying all actions.

Python callers can construct `RobotZones.from_dict(...)` and pass `zones=zones` to `synthesize_mission`, `load_policy` and `RobotRunTrace`. The core zone validation has no third-party dependencies.

## Run it

Use Python 3.10 or newer. The core handoff has **no third-party dependencies**. From the extracted project folder:

```shell
python scripts/inspect_group1.py
python examples/group2_starter.py --model toy
python examples/group3_starter.py
python -m unittest discover -s tests -v
```

To inspect the paper-resolution grid without computing the entire abstraction:

```shell
python scripts/inspect_group1.py --profile paper
```

The demo computes three representative pairs only: ordinary motion, angular wraparound, and a possible workspace exit. Regenerate its small JSON snapshot with:

```shell
python scripts/inspect_group1.py --output examples/data/robot_handoff_demo.json
```

The scripts locate `src/` themselves; installation is optional. If a different project wants to import this package normally, run `python -m pip install -e .` in this folder first.

## Plot the actual computation

```shell
python scripts/plot_robot_computation.py --show
```

This runs the existing three-pair Group 1 computation once, saves its exact output to `reports/robot-computation.json`, and plots those values to `reports/robot-computation.png`. It shows the regions, source cells, computed one-step enclosures, candidate successor cells, angular wraparound, and possible workspace exit. The queries are separate computations, not successive steps of a trajectory. The x-y projection merges heading cells; the figure reports both the full successor count and distinct positional-cell count.

To plot the data produced by your normal computation directly:

```shell
python scripts/inspect_group1.py --output reports/computation.json --plot reports/computation.png --show
```

To plot a saved computation without rerunning it:

```shell
python scripts/plot_robot_computation.py --input reports/computation.json --show
```

Only plotting requires Matplotlib (`python -m pip install -e ".[plots]"`); the core computation remains standard-library only. Omit `--show` to save the figure without opening a window.

### Record and plot actual controller trajectories

`RobotRunTrace` records the actual model updates while your controller supplies the actions. At the start of a real simulation, create a recorder using that run's model, grid, controls, initial state and controller name. Replace that run's `model.step(x, controls.p(sigma), w)` call with `trace.step(sigma, w)`, then save at the end:

```python
from symbolic_control import RobotRunTrace, save_run_traces

trace = RobotRunTrace(model, grid, controls, initial_state,
                      name="run-1", controller="my actual controller")
# Inside your existing simulation loop, after computing sigma and w:
x_next = trace.step(sigma, w)
# At the end of the run:
trace.save("reports/run.json")
# For a collection of actual runs, including disturbance experiments:
# save_run_traces(recorded_traces, "reports/runs.json")
```

```shell
python scripts/plot_robot_computation.py --input reports/run.json --output reports/trajectory.png --show
```

Trajectory plots use only the recorded states. Nominal and disturbed runs appear in separate panels when both exist; counts come from the log, and disturbances are never generated by the plotting script. Logged controls, disturbances, state continuity, dynamics and cell IDs are validated before plotting. This is a consistency check, not proof that the logged controller was synthesized or that it is robust. Lines join discrete samples and do not assert between-sample collision safety.

The end-to-end `scripts/run_robot.py` command above produces these real controller-run logs. The three-pair inspection command produces enclosure plots. The waypoint demo below is separate.

## Illustrative waypoint demo

```shell
python scripts/visualize_robot.py
```

Open `reports/robot-path.html` in a browser. Play, pause, step or scrub through either mission: R1 then R3, or R2 then R3. The map shows the exact region boxes, robot position and heading, traveled and full paths, and the optional 0.5 m positional grid. Playback speed changes only the animation speed; model steps remain 1 second. The triangle is a position/heading marker, not a physical footprint. Motion between samples is interpolated for display.

These are **illustrative nominal trajectories**, generated by a waypoint follower using `RealModel.step`, the demo profile's sampled controls, and zero disturbance. They are not synthesized policies and establish no robustness guarantee for disturbances. The generator validates ordered region visits and rejects forbidden-region contact along the displayed straight segments. The full three-dimensional state is used in the dynamics; the grid overlay is its positional projection.

Use `--output PATH` to change the destination or `--fragment` for inline Codex display. No server or third-party packages are needed.

## What to give the other groups

Share this whole folder, or the supplied source ZIP. The ZIP contains source, examples, fixtures, documentation, and tests.

| Recipient | Start with | Purpose |
| --- | --- | --- |
| Group 2 | `examples/group2_starter.py`, `examples/toy_model.json` | An immediately usable `g(xi,sigma)` adapter for the toy graph or selected robot pairs. |
| Group 3 | `examples/group3_starter.py`, `examples/toy_model.json` | Labeled test states for developing the automaton/product and shared robot region predicates. |
| Both | `docs/interface_contract.md` | IDs, function signatures, boundary conventions, return types, and uncertainty semantics. |
| Both | `examples/data/robot_handoff_demo.json` | Three real robot enclosure examples; explicitly a partial sample, not a complete graph. |

## Minimal Python use

```python
from symbolic_control import (
    demo_config, RealModel, UniformStateGrid, ControlGrid, reachable_set,
)

robot_cfg, grid_cfg = demo_config()
model = RealModel(robot_cfg)
grid = UniformStateGrid(robot_cfg, grid_cfg)
controls = ControlGrid(robot_cfg, grid_cfg)

xi = grid.q((1.25, 1.25, 0.0))
sigma = 7
u = controls.p(sigma)                  # (0.625, 0.0) in either profile
cell = grid.cell_bounds(xi)            # Entire closed source cell
Y = reachable_set(xi, sigma, grid, controls, model)

print(Y.boxes, Y.outside_possible)
print(model.step((1.25, 1.25, 0.0), u, (0.0, 0.0, 0.0)))
```

## Files implemented now

```text
src/symbolic_control/
    config.py               Physical parameters; demo and paper profiles
    geometry.py             Closed boxes, circular heading, reachable-set type
    robot_model.py          Deterministic discrete update with explicit disturbance
    discretization.py       q, p, cell IDs/bounds and intersection queries
    overapproximation.py    Global bounded-Jacobian one-step enclosures
    regions.py              Exact paper regions and certain/possible membership
    __init__.py             Stable public imports
examples/
    group2_starter.py        On-demand transition adapters; no synthesis
    group3_starter.py        Label/region access; no mission controller
    toy_model.json          Six artificial interior states plus outside state 0
    data/robot_handoff_demo.json
scripts/inspect_group1.py    Demonstration and small JSON export
tests/                      Mathematical and integration checks
docs/interface_contract.md  Shared contract for Groups 1, 2 and 3
```

The longer `GROUP1_PROJECT_GUIDE.md` describes the target architecture. This README describes what is implemented in version 0.1.

## Physical model and profiles

```text
px_next   = px + tau * (v*cos(theta) + wx)
py_next   = py + tau * (v*sin(theta) + wy)
theta_raw = theta + tau * (omega + wtheta)
theta_next = wrap_angle(theta_raw)
```

Both profiles use the paper's physical parameters with position bounds `[0,10]^2`, heading on the circle, `tau=1`, linear control bounds `[0.25,1]`, angular control bounds `[-1,1]`, and disturbance bounds `[-0.05,0.05]^3`. The profiles differ only in state-grid resolution.

| Profile | Interior cells | States including outside | Controls |
| --- | --- | --- | --- |
| `demo` | `20*20*12 = 4,800` | 4,801 | 15 |
| `paper` | `100*100*30 = 300,000` | 300,001 | 15 |

Both profiles enumerate the same 15 controls using linear speeds `(0.25, 0.625, 1)` and angular speeds `(-1, -0.5, 0, 0.5, 1)`, with angular speed varying fastest. Every allowed control commands forward motion. State 0 is outside the position workspace. Heading wraparound never causes a workspace exit.

Rebuild transition data and policies previously computed with minimum speed 0. The first two sampled linear speeds are now 0.25 and 0.625. Existing policy caches are checked against the complete configuration. Use `--rebuild` with `scripts/run_robot.py` to recompute a policy when the saved bounds differ from the current configuration. Report winning-set counts with the configuration and synthesis method used for the run.

## What this version establishes

- The APIs are runnable and the toy graph is complete, including a nondeterministic action with both safe and unsafe successors.
- Robot enclosures cover entire source-cell closures and bounded disturbances using the analytic growth-bound construction, with a global derivative bound.
- Robot transitions can be queried on demand. There is no precomputed full robot graph.
- Region predicates distinguish whole-cell inclusion from possible intersection. Group 3 must handle ambiguous labels conservatively.
- The implementation uses ordinary floating-point arithmetic, numerical padding and outward endpoint nudges. It is a development prototype, **not a numerically certified controller pipeline**. The analytic formula and numerical limitation are explained in the contract.

Full-table storage and a certified numerical backend remain later work. The optional `synthesis.py` integration supplies finite-mission controllers and synthesized closed-loop simulation using an implicit box transition representation. The separate interactive waypoint demo remains illustrative. The coarse profile is for integration; a nonempty winning controller on that grid is not promised.

The model follows Sections 1.1.3 and 3 of the supplied study paper. This version was written locally from those equations and the agreed team interfaces; no external repository code is included.
