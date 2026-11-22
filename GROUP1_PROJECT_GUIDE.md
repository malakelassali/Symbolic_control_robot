# Robot symbolic control: Group 1 project guide

Prepared on 28 October 2026. Scope: the robot in Section 3 of the supplied paper. Your team also has the circular-building task, but the design below develops only the robot work. This is a file-by-file implementation specification; the proposed Python modules are not implemented by this document.

**Implementation update:** a version 0.1 starter now exists in this workspace. See `README.md` for the implemented subset and runnable commands, and `docs/interface_contract.md` for its exact handoff contract. Both robot profiles use the paper's minimum linear speed of 0.25 and sampled speeds `(0.25, 0.625, 1)`. The profiles differ only in state-grid resolution. This guide remains the broader target architecture based on the paper; optional dependencies and later-stage files described below are not all part of the starter.

## 1. Assessment of your proposed split

**The split is sound at the level of responsibilities. Keep `robot_model.py`, `discretization.py`, and `overapproximation.py`: they are the three core modules Group 1 needs.** They do not, by themselves, specify a complete and reliably integrable deliverable.

Group 1 should provide the continuous dynamics, state cells, finite controls, abstraction/concretization interfaces, and a sound one-step reachable-set enclosure. Group 2 should assemble the nondeterministic transition relation from those enclosures and synthesize elementary controllers. Group 3 should implement the mission automaton, the product, and the controller with memory, reusing Group 2's reachability algorithm.

| Proposed item | Assessment | Necessary clarification |
| --- | --- | --- |
| Robot dynamics | Correct | Implement the three-state unicycle, including the sampling period and bounded disturbances. |
| State discretization and `q` | Correct | Fix cell boundaries, integer IDs, angle periodicity, and the outside state. |
| Control discretization and `p` | Correct | Fix the actual control values and their enumeration order. |
| Reachable enclosures `Y` | Correct and essential | Enclose every initial point in the cell and every allowed disturbance. Center simulation alone is insufficient. |
| Group 2 constructs `g` | Correct | Preserve all possible successors, including exit from the workspace. |
| Group 3 reuses reachability | Correct | Group 2 must expose a solver that also works on product states. |
| Numerical simulation | Missing from the split | Assign integration and closed-loop simulation explicitly, after the three groups' core work. |
| Shared formats and verification | Mentioned but underspecified | Turn them into an explicit interface contract before independent coding. |

Group 1 should read Sections **1.1.1, 1.1.2, 1.1.3, 1.2, 3.1, and 3.2**. The original split omits Section 3.2, which supplies the grid and derivative bounds. Section 1.1.2 explains the inclusion that Group 1's `Y` must satisfy, even though Group 2 owns transition construction. Section 1.2 explains how `q` and `p` are used online. The reference in Section 3.2 to bounded-derivative analysis in Section 2.2.1 appears to be a cross-reference typo: the construction is in Section 1.1.3.

## 2. The exact robot problem

Use `x = (px, py, theta)`, `u = (v, omega)`, and `w = (wx, wy, wtheta)`. The paper's discrete-time model is

```text
px_next    = px    + tau * (v * cos(theta) + wx)
py_next    = py    + tau * (v * sin(theta) + wy)
theta_raw  = theta + tau * (omega + wtheta)
theta_next = wrap_angle(theta_raw)
```

All three updates use the old state. This is the paper's discrete update, not an exact integration of a continuous circular arc. A different integrator changes the system being abstracted and requires a matching reachable-set calculation.

| Quantity | Paper value |
| --- | --- |
| Position domain | `[0, 10] x [0, 10]` |
| Heading | A circle, represented canonically as `[-pi, pi)` |
| Sampling period `tau` | `1.0` second |
| Linear velocity | `[0.25, 1.0]` |
| Angular velocity | `[-1.0, 1.0]` |
| Disturbance set | `[-0.05, 0.05]^3` |
| State grid | `100 x 100 x 30` cells |
| Control grid | `3 x 5` values |
| Interior cells | `300,000` |
| Total symbolic states | `300,001`, including outside state `0` |
| Symbolic controls | `15` |

Uniform control sampling including endpoints gives

```text
v_values     = [0.25, 0.625, 1.0]
omega_values = [-1.0, -0.5, 0.0, 0.5, 1.0]
```

Both project profiles use the paper's linear bounds `[0.25,1]`. The disturbance bounds are sets of allowed values; there is no probability distribution in the abstraction problem. A random distribution can be chosen later for simulation.

The workspace map has two positional dimensions, but the robot's **state has three dimensions**. A 2D plot is entirely compatible with the full model. A model containing only `(px, py)` and independently commanded horizontal/vertical velocities is a different model.

## 3. Recommended project tree

The tree shows what to implement now, what can wait, and where later work fits. Python files marked `later` are locations for future work, not Group 1 assignments. Generated outputs are examples of output layout, not source files to hand-write.

```text
symbolic-control/
|-- README.md
|-- pyproject.toml
|-- .gitignore
|-- docs/
|   |-- group1_design.md
|   `-- interface_contract.md
|-- src/
|   `-- symbolic_control/
|       |-- __init__.py
|       |-- config.py
|       |-- geometry.py
|       |-- robot_model.py
|       |-- discretization.py
|       |-- overapproximation.py
|       |-- regions.py
|       |-- data_io.py                         [optional initially]
|       |-- synthesis/                         [Group 2, later]
|       |   |-- __init__.py
|       |   |-- symbolic_model.py
|       |   |-- predecessor.py
|       |   |-- safety_controller.py
|       |   `-- reachability_controller.py
|       |-- mission/                           [Group 3, later]
|       |   |-- __init__.py
|       |   |-- specification_automaton.py
|       |   |-- labeling.py
|       |   |-- product_system.py
|       |   `-- dynamic_controller.py
|       |-- simulation.py                      [integration, later]
|       `-- visualization.py                   [integration, later]
|-- scripts/
|   |-- inspect_group1.py
|   |-- build_reachable_sets.py                [optional initially]
|   `-- run_robot.py                           [later]
|-- tests/
|   |-- test_robot_model.py
|   |-- test_geometry.py
|   |-- test_discretization.py
|   |-- test_overapproximation.py
|   |-- test_regions.py
|   `-- test_data_io.py                        [if persistence is added]
|-- data/                                      [generated]
|   `-- abstraction/paper/
|       |-- manifest.json
|       `-- chunk_00000.npz
`-- reports/                                   [generated]
    |-- group1_summary.json
    `-- figures/
        |-- environment.png
        |-- grid_slice.png
        `-- reachable_examples.png
```

This is a small Python package with scripts and tests. A GUI, GPU backend, web app, and physics engine are optional extensions. They are not prerequisites for the mathematical pipeline. A notebook can be added for presentation; reusable algorithms should remain in the Python modules.

## 4. Group 1 files and their contents

### `config.py`: one source of numerical parameters

Define small validated configuration dataclasses:

```python
@dataclass(frozen=True)
class RobotConfig:
    tau: float
    state_lower: tuple[float, float, float]
    state_upper: tuple[float, float, float]
    control_lower: tuple[float, float]
    control_upper: tuple[float, float]
    disturbance_lower: tuple[float, float, float]
    disturbance_upper: tuple[float, float, float]

@dataclass(frozen=True)
class GridConfig:
    state_counts: tuple[int, int, int]
    control_counts: tuple[int, int]

def paper_config() -> tuple[RobotConfig, GridConfig]: ...
def demo_config() -> tuple[RobotConfig, GridConfig]: ...
```

`paper_config()` uses `(100, 100, 30)` state cells and `demo_config()` uses `(20, 20, 12)`, giving 300,000 and 4,800 interior states respectively. Both use 15 controls with sampled linear speeds `(0.25, 0.625, 1)` and share the same physical configuration. Rebuild any transition data and controllers computed with zero-speed controls. The demo's role is integration and debugging; do not assume that its coarse grid yields a nonempty winning controller.

Validate dimensions, finite numbers, positive sampling period, ordered bounds, and positive integer grid counts. Construct edges and control arrays in the relevant classes rather than independently repeating them across modules. Keep the named paper profile distinct from any changed experiment.

### `geometry.py`: shared boxes and circular-angle handling

Define a closed axis-aligned `Box` with immutable lower/upper tuples. Let the basic box work in any dimension; this is also useful when the building task is added.

```python
@dataclass(frozen=True)
class Box:
    lower: tuple[float, ...]
    upper: tuple[float, ...]
    # center, radius, contains(point), intersects(other), is_subset_of(other)

@dataclass(frozen=True)
class ReachableSet:
    boxes: tuple[Box, ...]
    outside_possible: bool

def wrap_angle(theta: float) -> float: ...
def split_angle_box(lifted_box: Box) -> tuple[Box, ...]: ...
```

`wrap_angle(theta) = ((theta + pi) % (2*pi)) - pi`. Thus `pi` and `-pi` map to the same canonical heading.

`split_angle_box` takes a box whose third coordinate is an **unwrapped interval**, and returns one or two boxes on the canonical circle. An angular interval that covers at least a full turn becomes the full angular range. Keep the positional coordinates unchanged.

For example, an interval `[pi - 0.02, pi + 0.03]` becomes `[pi - 0.02, pi]` together with `[-pi, -pi + 0.03]`. Handle exact contact with the seam as well: the point `pi` is the point `-pi`. A closed interval ending exactly at `pi` must not lose its successor in the first angular cell. This can be handled by retaining the alias endpoint when splitting and by consistent circular intersection logic.

Validate lower <= upper and finite coordinates. Degenerate boxes are allowed: singleton endpoints are useful at the seam. Distinguish closed boxes used for enclosures from the half-open cells used to give `q` a unique result.

`outside_possible` means the returned enclosure extends beyond the position workspace. It is a conservative possibility, not a claim that every actual trajectory exits. Do not use angular wraparound to set this flag.

### `robot_model.py`: the physical one-step function

Provide a small `RealModel` that holds `RobotConfig`:

```python
class RealModel:
    def step_unwrapped(self, x, u, w): ...
    def step(self, x, u, w): ...
    def valid_control(self, u) -> bool: ...
    def valid_disturbance(self, w) -> bool: ...
```

- `step_unwrapped` implements the three equations before modulo reduction. It is used for reachable-set analysis.
- `step` applies the same update and normalizes only the resulting heading. It is used in simulation.
- Validate vector shapes `(3,)`, `(2,)`, `(3,)` and finite values. Reject invalid controls/disturbances with a documented exception.
- Preserve positions that leave `[0,10]^2`. Clamping them would change the dynamics and hide failure.
- Accept `w` explicitly. Randomness belongs in a simulation caller, so dynamics and tests remain deterministic.
- Keep plotting, discretization, graph construction, and controller selection out of this file.

If a simulator later applies a controller, its loop will be `xi = grid.q(x)`, `sigma = controller(...)`, `u = controls.p(sigma)`, and `x = model.step(x, u, w)`. Group 1 supplies all of these operations except the controller.

### `discretization.py`: cells, IDs, `q`, and `p`

Two classes are sufficient:

```python
class UniformStateGrid:
    def q(self, x) -> int: ...
    def indices_to_id(self, indices) -> int: ...
    def id_to_indices(self, xi: int) -> tuple[int, int, int]: ...
    def cell_bounds(self, xi: int) -> Box: ...
    def cell_center(self, xi: int): ...
    def iter_state_ids(self): ...
    def iter_intersecting_cells(self, box: Box): ...

class ControlGrid:
    def p(self, sigma: int): ...
    def iter_control_ids(self): ...
```

Adopt the following explicit indexing contract. Other conventions are valid, but every group must use the same one.

```text
outside state: xi = 0
interior states: xi = 1, ..., Nx * Ny * Ntheta
cell indices: ix = 0, ..., Nx-1, etc.

xi = 1 + ((ix * Ny + iy) * Ntheta + itheta)

control IDs: sigma = 0, ..., Nv * Nomega - 1
sigma = iv * Nomega + iomega
p(sigma) = (v_values[iv], omega_values[iomega])
```

The angular index varies fastest in state enumeration; the angular control varies fastest in control enumeration. Derive the inverse with integer division/remainders. Do not infer enumeration order from dictionary insertion or unordered sets.

Boundary rules:

1. Interior position bins are left-closed and right-open. The final positional bin includes the domain's upper endpoint, `10`.
2. Normalize a finite heading before looking up its bin. Use `[-pi, pi)` for unique point lookup.
3. Return `0` when either position is strictly outside the domain. The points `0` and `10` themselves are inside.
4. Reject NaN, infinity, and invalid vector shapes rather than assigning them a cell.
5. `cell_bounds(xi)` returns the **closure** of the cell, as required by the reachable-set inclusion. `cell_bounds(0)` raises an exception because the outside region is not one finite box.
6. Never clamp an actually outside coordinate into a border cell. A narrowly targeted treatment of the exact upper endpoint is different from clamping arbitrary values.

Store the grid edges and formulas, not 300,000 Python cell objects. `iter_intersecting_cells` should compute candidate index ranges and enumerate only relevant cells. Conservative intersection with cell closures can add boundary successors; this is sound but may reduce the winning set. Treat the angular seam consistently with `q`.

Providing this grid-intersection helper does not transfer ownership of transition construction to Group 1. Group 2 still constructs and stores `g`.

### `overapproximation.py`: the central mathematical deliverable

Expose:

```python
def derivative_bounds(model: RealModel, u=None): ...

def reachable_box_unwrapped(
    cell: Box, u, model: RealModel
) -> Box: ...

def reachable_set(
    xi: int, sigma: int, grid: UniformStateGrid,
    controls: ControlGrid, model: RealModel
) -> ReachableSet: ...

def iter_reachable_sets(grid, controls, model, state_ids=None): ...
```

The iterator yields `(xi, sigma, reachable_set)` for interior cells only. It should support a subset of state IDs, so Group 2 can request individual enclosures or consume a stream. Do not allocate a giant dictionary on import.

For a closed cell `[a,b]` and disturbance box `[w_lower,w_upper]`, calculate

```text
x_center = (a + b) / 2
x_radius = (b - a) / 2
w_center = (w_lower + w_upper) / 2
w_radius = (w_upper - w_lower) / 2

c = model.step_unwrapped(x_center, u, w_center)
r = Dx @ x_radius + Dw @ w_radius
Y_lifted = Box(c - r, c + r)
```

The bounded-derivative construction in the paper uses the componentwise absolute Jacobian bounds

```text
Dx = [[1, 0, tau * v_max],
      [0, 1, tau * v_max],
      [0, 0, 1]]

Dw = tau * I_3
```

Here `v_max = 1.0` bounds the magnitude of all allowed linear controls. These bounds follow because the angular derivatives of the position update are `-tau*v*sin(theta)` and `tau*v*cos(theta)`. For a fixed symbolic control, replacing `v_max` by `abs(v)` is a valid tighter option; record that change in the method metadata. Use the global bound first to match the paper's construction.

For the paper grid and global bound:

```text
x_radius = (0.05, 0.05, pi/30)
w_radius = (0.05, 0.05, 0.05)
r = (0.204719755..., 0.204719755..., 0.154719755...)
```

The correctness obligation is

```text
for all x in closure(cell(xi)) and all w in W:
    model.step(x, p(sigma), w) belongs to union(Y.boxes)
```

Compute the bound before wrapping the heading, then split the resulting angular interval. The modulo function is discontinuous in its interval representation; differentiating it directly or wrapping lower/upper bounds independently invalidates the argument.

Do not assume the unicycle is globally cooperative. The sine/cosine derivative signs change across headings, so the two-corner rule for cooperative systems is not generally applicable. Even checking only interval endpoints can miss a trigonometric extremum: `cos(theta)` on `[-0.1,0.1]` is largest at the interior point `0`.

Do not clip positional bounds to the workspace. Compute `outside_possible` using strict crossing of the position bounds and preserve the full boxes. Group 2 needs to know about these possible exits.

The derivation is an enclosure proof over real numbers. Floating-point implementation needs outward enclosures as well if you claim numerical certification. Use a justified interval/directed-rounding method or a documented bound on accumulated numerical error. Applying `nextafter` only once at the end is not, by itself, a proof that all intermediate and trigonometric rounding errors are covered. Random containment tests help find implementation mistakes; they do not establish the universal inclusion.

### `regions.py`: shared environment geometry

Define the region boxes from Table 2, with full heading extent:

```text
R1 = [4.0, 5.0] x [8.5, 9.5] x full_circle
R2 = [8.5, 9.5] x [2.0, 3.0] x full_circle
R3 = [2.0, 3.0] x [0.5, 1.5] x full_circle
R4 = [3.0, 7.0] x [3.0, 7.0] x full_circle
```

Provide `paper_regions() -> dict[str, Box]`. Reuse `Box` operations for containment and intersection; do not duplicate region coordinates in plotting or mission code. Region geometry is a small shared responsibility that Group 1 can establish immediately. The finite-state mission and its labeling policy remain Group 3's work.

Pass both containment and intersection information to the labeling discussion. A target can be declared certainly reached only when the whole relevant cell is in it. A forbidden region cannot be declared avoided merely because the cell center lies outside it. If cells straddle label boundaries, Group 3 needs a conservative treatment, such as possible labels handled as uncertainty, or a partition/region convention that makes labels uniform. The paper writes `Qi = {xi : Xxi is a subset of Ri}`; transferring a positive target label and proving avoidance are distinct obligations. Document any conservative boundary treatment, since it can change results relative to the paper.

### `data_io.py`: optional persistence, after the in-memory API works

Groups can initially call Group 1's functions directly. Files containing every `Y` are not mandatory for the first handoff. Add persistence when repeat runs or separate computation make it useful.

```python
def save_manifest(path, robot_config, grid_config, regions, method): ...
def write_reachable_chunk(path, records): ...
def read_reachable_chunk(path): ...
def validate_manifest(manifest, expected_config): ...
```

Use JSON for readable metadata and NumPy `.npz` chunks for numeric arrays. A suitable ragged-box format is:

```text
pair_ids:          shape (P,), integer
offsets:           shape (P+1,), integer
lower:             shape (B,3), float
upper:             shape (B,3), float
outside_possible:  shape (P,), bool

pair_id = (xi - 1) * n_controls + sigma
boxes for record j are lower/upper[offsets[j]:offsets[j+1]]
```

Use `allow_pickle=False` when loading; no object arrays are needed. Preserve multiple boxes for periodic wrapping. Include a schema version, model ID such as `unicycle_discrete_v1`, all physical bounds, sampling period, cell counts, exact control values/order, state-ID formula, angle convention, outside-state convention, method identifier, numerical enclosure policy, chunk list, and a configuration fingerprint. Reject incompatible saved data.

At the paper resolution, there are 4.5 million cell-control pairs. Just six float64 bounds per pair require 216,000,000 bytes, about 206 MiB, before periodic splits, indices, and Python overhead. A dictionary of nested objects can be substantially larger. Process batches and let Group 2 turn enclosures into sparse successor lists without keeping both complete representations in memory. Avoid a dense state-by-control-by-state tensor.

### `__init__.py`: package entry points

Expose only stable public objects that callers need, or leave this file minimal. Importing the package must not build the abstraction, start a plot, create files, or run a simulation. Use explicit main guards in scripts.

### `scripts/inspect_group1.py`: a small, reproducible demonstration

Load the demo or paper configuration, print model and grid counts, check selected `q`/`p` examples, and compute selected reachable sets. Produce the environment plot, a fixed-heading grid slice, and examples of ordinary, wraparound, and workspace-exit enclosures. Any sampled successor points shown in a plot are illustrations, not the method used to construct the enclosure.

Write a small summary with the selected configuration, method, number of pairs actually computed, elapsed time, and verification outcomes. Do not label a run over a few cells as the time to build the complete abstraction. Keep plotting dependencies here or in later visualization code, rather than in the mathematical modules.

### `scripts/build_reachable_sets.py`: optional batch export

Accept a configuration profile, output directory, and batch size. Iterate over interior state-control pairs, write validated chunks using `data_io.py`, and record metadata. It orchestrates existing functions; it should not contain a second implementation of the robot or enclosure formula. Add it only after the small demonstration and core verification work.

### Project and documentation files

| File | Contents |
| --- | --- |
| `pyproject.toml` | Package metadata, Python requirement, `src` package discovery, NumPy dependency, plotting extra, pytest development extra, and pytest configuration. A NumPy-based implementation is sufficient initially. |
| `README.md` | Problem statement, robot equations or link to their derivation, installation, demo command, test command, configuration profiles, group responsibilities, and references. |
| `.gitignore` | Virtual environments, `__pycache__`, bytecode, test caches, build metadata, and large generated abstraction/plot outputs. |
| `docs/group1_design.md` | Mathematical derivation, parameter tables, conventions, limitations, and the rationale for the chosen overapproximation. This guide can be its initial content. |
| `docs/interface_contract.md` | Public signatures, vector/box shapes, numbering, periodicity, exceptions, region predicates, and the handoff example below. |

With the suggested package configuration, the working commands can be `python -m pip install -e ".[dev,plot]"`, `python -m pytest`, and `python scripts/inspect_group1.py --profile demo`. These are proposed commands for the eventual implementation, not commands already supported by this workspace.

## 5. Exact handoff to Group 2

The handoff should consist of callable interfaces and a verified small example, with optional cached full-resolution data.

```python
robot_cfg, grid_cfg = paper_config()
model = RealModel(robot_cfg)
grid = UniformStateGrid(robot_cfg, grid_cfg)
controls = ControlGrid(robot_cfg, grid_cfg)

xi = grid.q(x)
cell = grid.cell_bounds(xi)  # interior IDs only
u = controls.p(sigma)
Y = reachable_set(xi, sigma, grid, controls, model)
```

The constructor signatures in the implementation must match these agreed interfaces. `xi` is an integer, `u` is a two-component numeric vector, and `Y` is a union of closed boxes plus the exit flag. `q` is not invertible: `cell_bounds` gives a region, not a unique continuous state. A cell center is a representative point, not a replacement for that region.

Group 2 assembles

```python
successors = set()
for box in Y.boxes:
    successors.update(grid.iter_intersecting_cells(box))
if Y.outside_possible:
    successors.add(0)
```

The helper enumerates interior cells only. It must handle the circular seam and never drop a possible successor at a boundary. Group 2 defines `g(0, sigma) = {0}` for all controls and excludes `0` from successful/safe sets. This absorbing failure state is a modeling convention for the specification; Group 1 does not compute a finite reachable box for its unbounded complement.

Group 2's predecessor should use

```text
xi belongs to Pre(R) iff there exists sigma such that
    g(xi,sigma) is nonempty AND g(xi,sigma) is a subset of R.
```

The nonempty condition avoids accepting an action merely because an empty set is a subset of every set. Reachability controllers must also retain progress ranks/layers: an action that keeps the system somewhere in the final winning set need not eventually reach the goal.

This division keeps the responsibilities clean: **Group 1 proves an enclosure of continuous successors; Group 2 translates that enclosure into all possible symbolic successors.**

## 6. Verification and completion criteria

The following tests protect the mathematical contract. They are more important than having a polished animation.

| Test file | Cases to cover |
| --- | --- |
| `test_robot_model.py` | Straight motion at heading `0`; straight motion at `pi/2`; simultaneous updates using the old heading; non-unit `tau`; disturbance contributions multiplied by `tau`; angular wrapping; workspace exit preserved; invalid arguments. |
| `test_geometry.py` | Disjoint/touching/contained boxes; invalid bounds; periodic normalization; seam crossing; exact seam endpoint; full-turn coverage. |
| `test_discretization.py` | ID/index round trips; `q(cell_center(xi)) == xi`; both workspace endpoints; exact internal edges; out-of-domain points; `q(...,pi) == q(...,-pi)`; exact control values and enumeration order; intersection on grid faces. |
| `test_overapproximation.py` | Expected derivative matrices and radii; fixed analytic cases; cell corners and disturbance extremes; random containment checks; intervals containing a trig extremum; exact angular seam contact; workspace exits; invalid outside-ID request. |
| `test_regions.py` | Exact paper coordinates and full heading extent; shared containment/intersection behavior. |
| `test_data_io.py` | Round-trip single-box and split-box records; exit flags preserved; incompatible metadata rejected; no object-array serialization. |

Use a small grid for exhaustive ID/cell checks and selected boundary cases at paper resolution. For sampled containment tests, compare wrapped successors to the union of returned boxes with the agreed seam semantics. A passing random test is evidence of implementation consistency, not the enclosure proof.

Before calling Group 1 complete, deliver:

1. The three core modules and their shared configuration/geometry dependencies.
2. The exact paper profile and an explicitly named small development profile.
3. Documented `q`, `p`, cell numbering, boundaries, outside state, and reachable-set representation.
4. The analytic bounded-derivative argument and its implemented numerical policy.
5. A reproducible small demonstration with ordinary, wraparound, and exit examples.
6. Passing targeted tests and a small handoff example that Group 2 can run.

A full cache of all 4.5 million enclosures is useful only if agreed with Group 2; the streaming API can be the primary deliverable.

An effective two-person division is: one person owns the dynamics, configurations, state/control grids, and their tests; the other owns geometry/periodicity, overapproximation, and their tests. Agree on the `Box`, `q`, `p`, and ID contracts together first. Share the region data, demo, and handoff documentation, then review each other's boundary behavior.

## 7. Brief continuation for the other groups

**Group 2:** implement the sparse nondeterministic model, the robust predecessor, safety fixed points, and reachability with ranks. Keep these algorithms independent of robot equations, so they also work on the product model and later on the building abstraction. A single shortest path through a graph is not a substitute for a policy that handles every allowed successor.

**Group 3:** build the mission automaton, its labeling contract, the product, and the controller memory/update functions. Preserve the paper's exclusive choice: visit `R1` or `R2`, then `R3`, while avoiding `R4` and the other choice before completion. It is not a mission to visit both `R1` and `R2` in sequence. Fix whether the current or successor cell updates automaton memory, including the initial observation, and use that convention throughout. The paper's finite accepting automaton describes completion of a finite mission prefix; if safety must continue afterward, specify a post-completion safe policy separately.

**Integration:** assign one owner for the loop `measurement -> q -> controller -> p -> model.step`, seeded disturbance experiments, and plots. The paper provides initial conditions `(0.5,4.5,0)`, `(0.5,4,0)`, and `(6.8,9,0)` that can later be used for comparison. Report abstraction time separately from synthesis and simulation time. The paper's approximately 3-minute abstraction and 9-minute synthesis are reference measurements on its stated MATLAB/hardware setup, not Python performance requirements. Its guarantees concern the specified discrete-time model; additional continuous-time collision guarantees require a matching between-sample analysis.

**Building task later:** add its own model and configuration and reuse appropriate grid/box, transition, and safety machinery. Do not force the building into `robot_model.py`. Its specification is safety, so a robot mission automaton is not inherently required. The building task has its own fixed granularity and reporting rules in the professor's slides.

## 8. What the public examples contribute

The following observations come from anonymous read-only inspection of repository trees and selected text files. No repository was forked or cloned, and no account interactions were performed. The architecture above is derived from the supplied paper and your team split; it does not reproduce repository implementations.

| Repository | Useful idea | Limit of the comparison |
| --- | --- | --- |
| [ahmedQuadimi/Symbolic-controller](https://github.com/ahmedQuadimi/Symbolic-controller) | A complete pipeline can be demonstrated with scripts/notebooks and optional visualization. | Its inspected `2DTotomata.py` combines many stages and uses a two-state planar model; use the paper to define the actual robot model. The separate 3D script was not audited. |
| [MouadHaikal/Symbolic-Control-Synth](https://github.com/MouadHaikal/Symbolic-Control-Synth) | Separation between continuous/discrete spaces and model analysis is useful. | Its GPU/C++/GUI architecture is much broader than a first implementation. Selected Python classes were inspected; the backend's guarantees were not audited. |
| [MouadBensafir/Symbolic-Control-of-a-Mobile-Robot](https://github.com/MouadBensafir/Symbolic-Control-of-a-Mobile-Robot) | Separate parameter, abstraction, controller, and plotting modules make the pipeline easier to follow. | Inspected parameters use `75 x 75 x 30`, rather than the paper's `100 x 100 x 30`. Treat these as experiment choices, not the assignment's source of truth. |
| [JALI-Zakariae/symbolic-control-robots](https://github.com/JALI-Zakariae/symbolic-control-robots) | The inspected notebook presents grids, safety, reachability, and automata in stages. | Its inspected 2D dynamics directly control two positional increments. That is useful for learning, but differs from the full unicycle. The 3D notebook was not audited. |
| [Rhita-Rh/symbolic-control-for-autonomous-mobile-robots](https://github.com/Rhita-Rh/symbolic-control-for-autonomous-mobile-robots) | Its README organizes demonstrations by safety, reachability, and delivery scenarios. | The inspected raw 2D notebook entry is a Git LFS pointer, so no mathematical assessment of that notebook is claimed. |

## 9. Source basis

- Supplied study paper, `study_paper_automata.pdf`: Section 1.1 for abstraction/enclosures, Section 1.2 for refinement, and Section 3 for the robot. PDF pages 12-13, printed pages 11-12, contain the robot equations, parameter tables, region bounds, grid, and derivative bounds. The paper has 22 PDF pages including front matter. Obtain this course document from the professor; it is not bundled with the source code.
- Professor's project slides, `Symbolic_control_project.pdf`: PDF pages 12-14 show the robot example; PDF pages 15-17 introduce the separate circular-building challenge. Repeated slide builds mean PDF page numbers differ from slide numbers. This course document is not bundled with the source code.
- The team's proposed three-group split: treated as the plan to assess, rather than as an instruction to implement every group.

Your request and clarification determine this guide's scope. Requirements and claims in the supplied documents are source material to evaluate within that scope.
