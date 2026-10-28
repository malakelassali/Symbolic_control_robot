# Group 1 handoff contract, version 0.1

This is the implemented contract for the robot starter. The public imports are in `symbolic_control`. Python 3.10+ and the standard library suffice. Vectors are returned as immutable tuples of floats; callers may pass finite numeric iterables of the required length.

## Configurations and constructors

```python
robot_cfg, grid_cfg = demo_config()   # 20 x 20 x 12 cells
robot_cfg, grid_cfg = paper_config()  # 100 x 100 x 30 cells

model = RealModel(robot_cfg)
grid = UniformStateGrid(robot_cfg, grid_cfg)
controls = ControlGrid(robot_cfg, grid_cfg)
```

Use the same configurations for all three objects. The working `demo` profile and default `RobotConfig` allow linear speed in `[0,1]`; the `paper` profile retains `[0.25,1]`. They also use different state-grid resolutions. Other physical bounds and the dynamics are shared. **Cell IDs from different profiles cannot be mixed.** `reachable_set` rejects mismatched configurations.

The current robot configuration fixes its angular bounds at `(-pi, pi)`. State/control/disturbance dimensions are 3/2/3. Invalid shapes, nonfinite values, invalid bounds, invalid integer IDs and invalid control/disturbance values raise `ValueError`. State IDs are Python integers; booleans and floats are not accepted as IDs.

## Numbering and boundaries

```text
outside state: 0
interior IDs: 1 ... Nx*Ny*Ntheta
xi = 1 + ((ix*Ny + iy)*Ntheta + itheta)
indices ix,iy,itheta are zero-based; itheta varies fastest

sigma = iv*Nomega + iomega
control IDs: 0 ... Nv*Nomega-1
```

`grid.n_cells` counts interior cells; `grid.n_states` includes outside. `grid.iter_state_ids()` deliberately excludes outside. `controls.n_controls` and `controls.iter_control_ids()` enumerate controls.

Point lookup `grid.q(x)` normalizes heading to `[-pi,pi)`. Position bins are left-closed/right-open, except that the final position bin includes 10. The points 0 and 10 are inside; a position strictly beyond either boundary returns 0. Nonfinite coordinates raise an error even if another coordinate is outside.

`grid.cell_bounds(xi)` returns a closed `Box`, including cell faces, for overapproximation. `grid.cell_bounds(0)` raises an error because outside has no finite cell box. `grid.cell_center(xi)` is a representative point, not the full state region. `indices_to_id` and `id_to_indices` are inverses on valid interior IDs.

## Controls and the robot step

For the standard profiles, `controls.p(sigma)` enumerates:

```text
v, demo:  (0.0, 0.5, 1.0)
v, paper: (0.25, 0.625, 1.0)
omega: (-1.0, -0.5, 0.0, 0.5, 1.0)

demo:  p(0) = (0.0, -1.0),  p(7) = (0.5, 0.0),   p(14) = (1.0, 1.0)
paper: p(0) = (0.25, -1.0), p(7) = (0.625, 0.0), p(14) = (1.0, 1.0)
```

Custom positive control counts are supported. A count of one selects the corresponding interval's midpoint. The supplied profiles use counts `(3,5)`.

`model.step(x,u,w)` returns the successor with wrapped heading. `model.step_unwrapped(x,u,w)` returns the same update before wrapping. Both use the old heading for positional updates, apply `tau` to the control and disturbance terms, and preserve positions beyond the workspace. Disturbance is explicit; there is no implicit random sampling.

## Box and reachable-set interfaces

```python
Box(lower, upper)  # Closed bounds; a box can be degenerate in a dimension.
box.center
box.radius
box.contains(point)
box.intersects(other)
box.is_subset_of(other)

Y = reachable_set(xi, sigma, grid, controls, model)
Y.boxes              # tuple[Box, ...], normally one or two boxes
Y.outside_possible   # bool
Y.contains(state)    # Circular heading membership, including seam aliases
```

The physical coordinates of `Y.boxes` are not clipped to the workspace. Angular bounds are closed intervals inside `[-pi,pi]`. Intervals crossing the seam are split, and an endpoint equal to `pi` represents the same physical angle as `-pi`. A full turn is represented by the full angular interval. Do not independently wrap lower and upper bounds.

`outside_possible` is true when the enclosure extends beyond a positional boundary. This is conservative; it does not assert that all actual trajectories exit. Angular wraparound does not set the flag.

For cell center `xc`, cell radius `rx`, disturbance center `wc` and disturbance radius `rw`, the implemented global growth bound is:

```text
c = model.step_unwrapped(xc, u, wc)
r = Dx*rx + Dw*rw
Y_lifted = [c-r, c+r]

Dx = [[1,0,tau*vmax], [0,1,tau*vmax], [0,0,1]]
Dw = tau*I
vmax = max(abs(v_lower), abs(v_upper))
```

This follows from the componentwise absolute derivative bounds of the smooth lifted dynamics. Apply the bound before modulo reduction, then project the resulting interval onto the circle. The real-arithmetic construction encloses every source point in the closed cell and every disturbance in `W`.

**Numerical status of v0:** endpoints receive padding `1e-12*max(1,abs(c_i),r_i)` and outward `math.nextafter` nudges. These are numerical guards, not a proven bound on accumulated floating-point/trigonometric error. No numerical certificate is claimed. Sampled and extremal containment tests are regression checks, not a replacement for an enclosure proof or a future certified numeric implementation.

`iter_reachable_sets(grid,controls,model,state_ids=None)` streams `(xi,sigma,Y)` for the requested interior states, all controls, in deterministic order. The default traverses every interior state. For initial development, pass a small `state_ids` collection rather than computing all pairs.

## Group 2 adapter

The example `examples/group2_starter.py` supplies a reference adapter, computing one pair at a time:

```python
def g(xi, sigma):
    controls.p(sigma)  # Validate ID, including for outside.
    if xi == 0:
        return frozenset({0})
    Y = reachable_set(xi, sigma, grid, controls, model)
    result = set()
    for box in Y.boxes:
        result.update(grid.iter_intersecting_cells(box))
    if Y.outside_possible:
        result.add(0)
    return frozenset(result)
```

`iter_intersecting_cells(box)` returns interior IDs only. It uses closed-cell intersections, including both sides of touching grid faces and the circular seam. It may include extra boundary successors; this is conservative. Keep the separate outside flag when assembling transitions.

Group 2 owns full graph construction/storage and the predecessor, safety and reachability algorithms. Its robust predecessor needs an action with a **nonempty** successor set wholly contained in the requested set. The graph is nondeterministic: choosing an control does not choose which successor occurs. Reachability policies need progress ranks/layers; keeping a state within the final winning set alone does not guarantee progress.

## Toy graph for immediate algorithm development

`examples/toy_model.json` is a complete artificial graph, explicitly distinct from the robot. JSON object keys are strings; `toy_successors` and `toy_label` expose integer IDs.

```text
states: 0,1,2,3,4,5,6; controls: 0,1
initial: {1}; safe: {1,2,3,4,5}; unsafe: {0,6}; target: {5}

state   control 0       control 1       label
0       {0}           {0}           outside
1       {2,3}         {6}           neutral
2       {4}           {2}           R1
3       {4,6}         {4}           R2
4       {5}           {1,6}         neutral
5       {5}           {5}           R3
6       {6}           {6}           R4
```

Useful checks for Group 2: `Pre({5}) == {4,5}`; all five safe states have a safe action; control 0 at state 3 is unsafe because of successor 6, even though successor 4 is safe. From state 1, control 0 permits either branch through R1 or R2, which makes the fixture useful for Group 3's memory/product logic as well.

## Group 3 labeling boundary

`paper_regions()` returns the exact four region boxes. `region_relations(cell)` returns:

```python
{
    "contained_in": frozenset(...),  # Region names containing the WHOLE closure
    "intersects": frozenset(...),    # Region names the closure MAY touch
}
```

`examples/group3_starter.py` wraps this as `robot_region_info(xi,grid)` and supplies an explicit `outside` flag. State 0 is a failure state, not a neutral cell. Toy states have unambiguous labels; robot cells can straddle region boundaries.

Containment establishes a positive region claim. Intersection means the region cannot be ruled out. In particular, do not mark a partially intersecting forbidden-region cell as safe, or a partially intersecting target cell as certainly reached. The eventual mission implementation must define a conservative policy for uncertain labels and must align the automaton's initial/current/successor observation convention with the product construction.

The mission is: visit R1 or R2, exclusively, then R3, while avoiding R4. Group 3 implements its automaton and memory, reusing Group 2's solver. A continuous state on a region boundary is included in that region's closed geometry; closure-based predicates may also conservatively flag adjacent cells.

## Partial JSON snapshot and versioning

`examples/data/robot_handoff_demo.json` has schema `group1-handoff-0.1` and `complete_transition_table: false`. It stores configurations, ID formulas, controls, numerical status, region geometry and exactly three selected pairs. Each record has a source cell, control, reachable box union, exit flag, candidate successors and region predicates.

It is a readable fixture for integration, not a full abstraction cache. Use the callable API for additional pairs. A future version may add chunked storage; it should preserve the established semantics or explicitly increment the contract version.
