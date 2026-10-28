# Group 1 starter, version 0.1

This first handoff gives Groups 2 and 3 working data and interfaces for the robot project while Group 1 continues development. It implements the paper's three-state discrete unicycle, state/input grids, one-step growth-bound enclosures, periodic headings, and the region geometry.

It also provides a small labeled artificial graph for testing the other groups' algorithms. Group 2's synthesis algorithms and Group 3's mission automaton are their own next steps.

## Run it

Use Python 3.10 or newer. There are **no third-party dependencies**. From the extracted project folder:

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
    demo_config, UnicycleModel, UniformStateGrid, ControlGrid, reachable_set,
)

robot_cfg, grid_cfg = demo_config()
model = UnicycleModel(robot_cfg)
grid = UniformStateGrid(robot_cfg, grid_cfg)
controls = ControlGrid(robot_cfg, grid_cfg)

xi = grid.q((1.25, 1.25, 0.0))
sigma = 7
u = controls.p(sigma)                  # (0.5, 0.0) in the demo profile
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

Both profiles use position bounds `[0,10]^2`, heading on the circle, `tau=1`, angular input bounds `[-1,1]`, and disturbance bounds `[-0.05,0.05]^3`. The working `demo` profile and default `RobotConfig` allow linear speed in `[0,1]`. The `paper` profile preserves the reference bounds `[0.25,1]`.

| Profile | Interior cells | States including outside | Inputs |
| --- | --- | --- | --- |
| `demo` | `20*20*12 = 4,800` | 4,801 | 15 |
| `paper` | `100*100*30 = 300,000` | 300,001 | 15 |

The 15 controls enumerate linear speeds `(0, 0.5, 1)` for `demo`, or `(0.25, 0.625, 1)` for `paper`, and angular speeds `(-1, -0.5, 0, 0.5, 1)`, with angular speed varying fastest. Zero commanded speed allows stopping or turning in place, although disturbances can still move the robot. State 0 is outside the position workspace. Heading wraparound never causes a workspace exit.

## What this version establishes

- The APIs are runnable and the toy graph is complete, including a nondeterministic action with both safe and unsafe successors.
- Robot enclosures cover entire source-cell closures and bounded disturbances using the analytic growth-bound construction, with a global derivative bound.
- Robot transitions can be queried on demand. There is no precomputed full robot graph.
- Region predicates distinguish whole-cell inclusion from possible intersection. Group 3 must handle ambiguous labels conservatively.
- The implementation uses ordinary floating-point arithmetic, numerical padding and outward endpoint nudges. It is a development prototype, **not a numerically certified controller pipeline**. The analytic formula and numerical limitation are explained in the contract.

Full-table storage, optimized abstraction, a certified numerical backend, controller synthesis, the mission automaton, closed-loop simulation, and visualization remain later work. The coarse profile is for integration; a nonempty winning controller on that grid is not promised.

The model follows Sections 1.1.3 and 3 of the supplied study paper. This version was written locally from those equations and the agreed team interfaces; no external repository code is included.
