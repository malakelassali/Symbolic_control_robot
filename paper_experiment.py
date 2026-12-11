"""mission (validation): robust mission synthesis on the paper-resolution grid.

Calls symbolic's unchanged g and its original reachability solver (independently
validated on a real paper-grid subgraph); vectorized's original vectorized synthesis
handles the complete grid. It does NOT
replace their algorithms or edit their files. Non-corridor successors are
mapped to the absorbing outside state, never silently dropped.

One prerequisite: abstraction must approve a tighter bound in its OWN file:
    src/symbolic_control/overapproximation.py
    reachable_box_unwrapped(...):
        dx, dw = derivative_bounds(model, u)   # was derivative_bounds(model)
This is mathematically sound because u is fixed for each symbolic control.

From the repository root:
    python paper_experiment.py --check
    python paper_experiment.py --quick
    python paper_experiment.py --full    # restricted paper-resolution corridor
    python paper_experiment.py --entire  # all 300,001 symbolic states

The --full run uses a restricted corridor. The --entire run computes ALL
300,001 symbolic states and tests the paper reference initial conditions.
The numerical floating-point enclosure limitations of abstraction remain.
"""
from __future__ import annotations

import argparse
from array import array
from pathlib import Path
import sys
import time

import numpy as np

PROJECT = Path(__file__).resolve().parent
sys.path.insert(0, str(PROJECT))
sys.path.insert(0, str(PROJECT / "src"))

from examples.transition_examples import robot_successors  # symbolic's original g adapter, unchanged
from symbolic_control.mission.product_system import (build_transition_csr, synthesize_product)
from examples.mission_controller import LABELS, LABEL_ID, automate_exemple, robot_label, synthesize  # vectorized, unchanged
from symbolic_control import ControlGrid, RealModel, UniformStateGrid, paper_config
from symbolic_control.overapproximation import derivative_bounds, reachable_box_unwrapped


def check_control_specific_bound(grid, controls, model) -> None:
    """Fail clearly if abstraction has not yet approved the necessary refinement."""
    xi = grid.indices_to_id((25, 10, 10))
    box = grid.cell_bounds(xi)
    u = controls.p(7)  # paper speed 0.625, so the two bounds differ
    enclosure = reachable_box_unwrapped(box, u, model)
    dx, dw = derivative_bounds(model, u)
    disturbance_radius = tuple((hi - lo) / 2 for lo, hi in
                               zip(model.config.disturbance_lower, model.config.disturbance_upper))
    expected_xradius = sum(dx[0][j] * box.radius[j] + dw[0][j] * disturbance_radius[j]
                           for j in range(3))
    observed_xradius = enclosure.radius[0]
    if abs(observed_xradius - expected_xradius) > 1e-8:
        raise RuntimeError(
            "abstraction still uses its GLOBAL speed bound in reachable_box_unwrapped().\n"
            "Ask abstraction to change only: dx, dw = derivative_bounds(model)\n"
            "to: dx, dw = derivative_bounds(model, u)\n"
            "Do not edit or commit their file as part of your contribution."
        )
    print("abstraction control-specific bound: VERIFIED")


def build_local_graph(grid, controls, model, bounds, *, progress=4000):
    """Use symbolic's unchanged g; map *all* escapes to losing state 0."""
    ix0, ix1, iy0, iy1 = bounds
    ntheta = grid.grid_config.state_counts[2]
    global_ids = np.empty(1 + (ix1 - ix0) * (iy1 - iy0) * ntheta, dtype=np.int32)
    global_ids[0] = 0
    k = 1
    for ix in range(ix0, ix1):
        for iy in range(iy0, iy1):
            for ith in range(ntheta):
                global_ids[k] = grid.indices_to_id((ix, iy, ith))
                k += 1

    # lookup[global state] = local state. 0 means outside the corridor.
    lookup = np.zeros(grid.n_states, dtype=np.int32)
    lookup[global_ids[1:]] = np.arange(1, len(global_ids), dtype=np.int32)

    labels = np.empty(len(global_ids), dtype=np.int8)
    labels[0] = LABEL_ID["outside"]
    for local_id in range(1, len(global_ids)):
        labels[local_id] = LABEL_ID[robot_label(int(global_ids[local_id]), grid)]

    offsets = array("q", [0])
    targets = array("i")
    t0 = time.perf_counter()
    for local_id, global_id in enumerate(global_ids):
        if progress and local_id % progress == 0:
            print(f"  {local_id:,}/{len(global_ids):,} states, "
                  f"{len(targets):,} entries", flush=True)
        for sigma in range(controls.n_controls):
            if local_id == 0:
                successor_local_ids = [0]
            else:
                successors = robot_successors(int(global_id), int(sigma),
                                               grid=grid, controls=controls, model=model)
                # Important: missing corridor states become a failure state.
                successor_local_ids = sorted({int(lookup[int(z)]) for z in successors})
            if not successor_local_ids:
                raise AssertionError(f"symbolic returned no successors for {(global_id, sigma)}")
            targets.extend(successor_local_ids)
            offsets.append(len(targets))

    print(f"Built {len(targets):,} original-symbolic successor entries "
          f"in {time.perf_counter() - t0:.1f}s", flush=True)
    return (global_ids, labels,
            np.frombuffer(offsets, dtype=np.int64),
            np.frombuffer(targets, dtype=np.int32))


def verify_selected_commands(ctrl, offsets, targets, n_controls, *, seed=0, checks=200):
    """Check EVERY successor of selected commands has a strictly smaller rank."""
    rng = np.random.default_rng(seed)
    candidate_pairs = []
    for psi in (0, 1, 2):
        states = np.flatnonzero(ctrl.rank[psi] > 0)
        n = min(checks // 3 + 1, len(states))
        if n:
            candidate_pairs.extend((psi, int(xi))
                                   for xi in rng.choice(states, size=n, replace=False))
    if not candidate_pairs:
        print("No non-final winning product states available for rank verification")
        return
    for psi, local in candidate_pairs:
        cmds = ctrl.h2[(psi, local)]
        if not cmds:
            raise AssertionError("A winning non-final state has no control")
        sigma = int(cmds[0])
        r = int(ctrl.rank[psi, local])
        start = int(offsets[local * n_controls + sigma])
        end = int(offsets[local * n_controls + sigma + 1])
        assert end > start
        for successor in targets[start:end]:
            successor = int(successor)
            next_psi = ctrl.h1(psi, successor)
            next_rank = int(ctrl.rank[next_psi, successor])
            if not (0 <= next_rank < r):
                raise AssertionError(f"Rank violation: {(psi,local,sigma,successor)}")
    print(f"Checked every successor for {len(candidate_pairs)} winning product-state actions: PASS")



def verify_real_robot_solver(grid, controls, model) -> None:
    """Genuine independent integration check, using the ORIGINAL symbolic solver.

    Build a small *real* robot abstraction near R3 (not the artificial toy).
    We conservatively map successors leaving its chosen finite submodel to
    state 0 (absorbing failure). symbolic's reachability solver runs on the
    corresponding product; vectorized's synthesis must give identical winning ranks
    and commands on that exact same restricted graph.

    This is a smoke/integration test, NOT a second 300k-state synthesis.
    symbolic's set/dictionary solver isn't optimized for 1.5m product states;
    vectorized's vectorized solver performs the scalable full-grid computation.
    """
    from math import pi
    from symbolic_control.mission.robust_validation import validate_robust_controller

    source = int(grid.q((2.55, 1.85, -pi/2)))
    physical_sigma = 7
    directly_reachable = robot_successors(
        source, physical_sigma, grid=grid, controls=controls, model=model
    )
    if not directly_reachable or any(robot_label(int(y), grid) != 'R3'
                                     for y in directly_reachable):
        raise AssertionError('Expected a real paper-grid transition entirely into R3')

    originals = [0, source] + sorted(int(x) for x in directly_reachable if x != source and x != 0)
    mapping = {orig: i for i, orig in enumerate(originals)}
    n_states = len(originals)
    # One local action, standing for the genuine original physical control ID 7.
    g_cache = {}
    for local, original in enumerate(originals):
        raw = robot_successors(int(original), physical_sigma, grid=grid,
                               controls=controls, model=model)
        g_cache[local] = frozenset(mapping.get(int(s), 0) for s in raw)
        if not g_cache[local]:
            raise AssertionError('symbolic returned empty transition set')

    label_names = [robot_label(int(x), grid) for x in originals]
    aut = automate_exemple()
    g = lambda xi, sigma: g_cache[int(xi)]  # local action 0 -> physical 7
    L = lambda xi: label_names[int(xi)]

    # This calls symbolic's ACTUAL synthesize_reachability_controller(),
    # via our existing product adapter, without changing that solver.
    symbolic_domain, symbolic_h2, symbolic_Xi0, symbolic_rank = synthesize_product(
        range(n_states), (0,), aut, g, L
    )
    offsets, targets = build_transition_csr(n_states, 1, g)
    labels = np.asarray([LABEL_ID[x] for x in label_names], dtype=np.int8)
    vectorized_ctrl = synthesize(offsets, targets, labels, aut, n_states, 1, verbose=False)
    validate_robust_controller(vectorized_ctrl, offsets, targets, chunk_states=24)

    if symbolic_Xi0 != set(int(x) for x in vectorized_ctrl.Xi0):
        raise AssertionError('symbolic and vectorized disagree about initial winning set')
    for local in range(n_states):
        for psi in aut.Q:
            winning = (local, psi) in symbolic_domain
            if winning != (int(vectorized_ctrl.rank[psi, local]) >= 0):
                raise AssertionError(f'symbolic/vectorized winning state mismatch: {(local, psi)}')
            if winning and symbolic_rank[(local, psi)] != int(vectorized_ctrl.rank[psi, local]):
                raise AssertionError(f'symbolic/vectorized rank mismatch: {(local, psi)}')
            if psi not in aut.F and symbolic_h2.get((psi, local), []) != vectorized_ctrl.h2[(psi, local)]:
                raise AssertionError(f'symbolic/vectorized command mismatch: {(local, psi)}')
    if (1, 1) not in symbolic_domain:
        raise AssertionError('symbolic failed to certify a real transition into R3 after R1')
    print('symbolic completed reachability solver + vectorized synthesis on a REAL robot subgraph: PASS')
    print(f'  {n_states} paper-grid robot states, {len(directly_reachable)} R3 successors, '
          'one original robot control (ID 7)')
    print('  Both solvers have identical product ranks and controls; symbolic files unchanged')

def main():
    ap = argparse.ArgumentParser(description=__doc__)
    modes = ap.add_mutually_exclusive_group(required=True)
    modes.add_argument("--check", action="store_true", help="check abstraction bound and symbolic solver on a real paper-grid subgraph")
    modes.add_argument("--quick", action="store_true", help="small restricted paper-grid regression")
    modes.add_argument("--full", action="store_true", help="formal R1 to R3 paper-grid corridor")
    modes.add_argument("--entire", action="store_true", help="entire 300,001-state paper grid (memory intensive)")
    ap.add_argument("--save", default=None, help="optional .npz output path with compact controller certificate")
    args = ap.parse_args()

    robot_cfg, grid_cfg = paper_config()
    grid = UniformStateGrid(robot_cfg, grid_cfg)
    controls = ControlGrid(robot_cfg, grid_cfg)
    model = RealModel(robot_cfg)

    check_control_specific_bound(grid, controls, model)
    verify_real_robot_solver(grid, controls, model)
    if args.check:
        return

    bounds = ((0, 100, 0, 100) if args.entire else
              (17, 53, 0, 100) if args.full else (14, 36, 2, 24))
    print("Paper resolution:", grid.grid_config.state_counts,
          "controls:", controls.n_controls,
          "corridor (ix0,ix1,iy0,iy1):", bounds, flush=True)
    global_ids, labels, offsets, targets = build_local_graph(grid, controls, model, bounds)
    aut = automate_exemple()
    ctrl = synthesize(offsets, targets, labels, aut,
                      len(global_ids), controls.n_controls, verbose=True)
    for psi in aut.Q:
        count = int(np.count_nonzero(ctrl.rank[psi] >= 0))
        mx = int(ctrl.rank[psi].max())
        print(f"  q{psi}: {count:,} winning local states; max rank={mx}")
    print("ROBUST WINNING INITIAL CELLS:", len(ctrl.Xi0))
    verify_selected_commands(ctrl, offsets, targets, controls.n_controls)
    if (args.full or args.entire) and len(ctrl.Xi0) == 0:
        raise AssertionError("The full corridor has no winning initial states; verify abstraction inputs and configuration")
    if len(ctrl.Xi0):
        print("Sample global state IDs and corresponding position centers:")
        for i in ctrl.Xi0[:min(5,len(ctrl.Xi0))]:
            orig = int(global_ids[int(i)])
            print(" ", orig, tuple(round(float(v),3) for v in grid.cell_center(orig)))
    if args.entire:
        print("\nPaper reference initial conditions:")
        for x0 in ((0.5, 4.5, 0.0), (0.5, 4.0, 0.0), (6.8, 9.0, 0.0)):
            global_xi = int(grid.q(x0))
            local_xi = global_xi  # the complete grid uses the same state IDs
            print(f"  {x0}: winning={ctrl.is_winning_start(local_xi)} "
                  f"(initial memory={ctrl.initial_memory(local_xi)})")
    if args.save:
        np.savez_compressed(args.save,
                            global_ids=global_ids,
                            labels=labels,
                            rank=ctrl.rank,
                            allowed=ctrl.allowed,
                            Xi0=ctrl.Xi0,
                            paper_grid_counts=np.array(grid_cfg.state_counts),
                            corridor_bounds=np.array(bounds))
        print("Controller certificate saved to:", args.save)
    if args.entire:
        print("Note: entire 300,001-state paper grid was included.")
        print("The symbolic completed solver was independently cross-checked on a real")
        print("paper-grid subgraph; vectorized's vectorized algorithm solved the entire graph.")
    else:
        print("Note: paper resolution is used inside a RESTRICTED corridor, not the entire grid.")
    print("This uses an analytic robust predecessor; the original team's floating-point "
          "enclosures are not independently numerically certified.")


if __name__ == "__main__":
    main()
