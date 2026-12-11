"""mission: specification automaton, labeling L, memory h1 and winning-state synthesis.

Interface exposed to the other groups (see build_robot_controller):
    controller.h1(psi, xi)           -> int   (memory update, psi = delta(psi_prev, L(xi)))
    controller.h2[(psi, xi)]         -> list of allowed control IDs ([] if not winning)
    controller.Xi0                   -> numpy array of winning initial state IDs
    controller.initial_memory(xi)    -> h1(q0, xi), the psi to use at the first time step
    controller.is_done(psi)          -> True once the automaton is in a final state

Closed loop (for the concretization):  xi = grid.q(x); psi = h1(psi, xi);
    sigma = pick from h2[(psi, xi)];  u = controls.p(sigma)
All IDs are plain Python ints (abstraction's grids reject numpy integers).

Usage:  python examples/mission_controller.py --mode toy|demo|paper
"""

from __future__ import annotations

import argparse
import random
import sys
import time
from array import array
from pathlib import Path

import numpy as np

# Same path trick as abstraction's starter (file in examples/); also works from the repo root.
_HERE = Path(__file__).resolve()
for _p in (_HERE.parents[1], _HERE.parents[0]):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from examples.transition_examples import load_toy_model, toy_successors
from symbolic_control import (OUTSIDE_STATE, ControlGrid, RealModel, UniformStateGrid,
                              demo_config, paper_config, reachable_set, region_relations)

# --------------------------------------------------------------------------------------
# 1. Label alphabet (abstraction's vocabulary) and specification automaton
# --------------------------------------------------------------------------------------
LABELS = ["neutral", "R1", "R2", "R3", "R4", "outside"]
LABEL_ID = {name: i for i, name in enumerate(LABELS)}


class Automate:
    """Finite automaton (Q, q0, F, delta). A transition that is not listed keeps the state."""

    def __init__(self, Q, q0, F, delta):
        self.Q = sorted(set(Q))
        if self.Q != list(range(len(self.Q))):
            raise ValueError("Automaton states must be 0..n-1")
        self.q0, self.F, self.delta = q0, set(F), dict(delta)
        if q0 not in self.Q or not self.F <= set(self.Q):
            raise ValueError("Invalid initial or final states")
        for (q, label), q2 in self.delta.items():
            if q not in self.Q or q2 not in self.Q or label not in LABEL_ID:
                raise ValueError(f"Invalid transition {(q, label)} -> {q2}")

    def step(self, q: int, label: str) -> int:
        return self.delta.get((q, label), q)

    def table(self, alphabet=LABELS) -> np.ndarray:
        """delta as an array [q, label_id] -> q'."""
        return np.array([[self.step(q, l) for l in alphabet] for q in self.Q], dtype=np.int8)


def automate_exemple() -> Automate:
    """'Go to R1 or R2 (only one of them), then R3, avoiding R4'.

    0 = start, 1 = R1 visited, 2 = R2 visited, 3 = sink (violation), 4 = final.
    RECONSTRUCTED from the text of the paper: compare with the figure of section 2.2.2.
    """
    d = {(0, "R1"): 1, (0, "R2"): 2,
         (1, "R3"): 4, (1, "R2"): 3,       # after R1: R3 ok, R2 forbidden
         (2, "R3"): 4, (2, "R1"): 3}       # after R2: R3 ok, R1 forbidden
    for q in (0, 1, 2):
        for bad in ("R4", "outside"):      # forbidden region or leaving the domain -> sink
            d[(q, bad)] = 3
    return Automate(Q=range(5), q0=0, F={4}, delta=d)


# --------------------------------------------------------------------------------------
# 2. Labeling L (the mission decisions belong to mission, see abstraction's docstring)
# --------------------------------------------------------------------------------------
def robot_region_info(xi: int, grid: UniformStateGrid) -> dict:
    if type(xi) is not int:
        raise ValueError("State ID must be an integer")
    if xi == OUTSIDE_STATE:
        return {"outside": True, "contained_in": frozenset(), "intersects": frozenset()}
    return {"outside": False, **region_relations(grid.cell_bounds(xi))}


def robot_label(xi: int, grid: UniformStateGrid) -> str:
    """Conservative labeling.
    outside      -> 'outside' (forbidden)
    touches R4   -> 'R4'      (forbidden: a cell that may contain a point of R4 is unsafe)
    inside R1-R3 -> that region (goal: the WHOLE cell must be inside, otherwise the robot
                    could be in the cell without being in the region)
    else         -> 'neutral'
    """
    info = robot_region_info(xi, grid)
    if info["outside"]:
        return "outside"
    if "R4" in info["intersects"]:
        return "R4"
    for r in ("R1", "R2", "R3"):
        if r in info["contained_in"]:
            return r
    return "neutral"


def build_labels(grid: UniformStateGrid) -> np.ndarray:
    return np.array([LABEL_ID[robot_label(xi, grid)] for xi in range(grid.n_states)], dtype=np.int8)


def toy_labels(fixture: dict) -> np.ndarray:
    return np.array([LABEL_ID[fixture["labels"][str(xi)]] for xi in fixture["states"]], dtype=np.int8)


# --------------------------------------------------------------------------------------
# 3. Transition function g in CSR form: successors of pair p = xi * n_controls + s
#    are targets[offsets[p]:offsets[p + 1]]
# --------------------------------------------------------------------------------------
def toy_to_csr(fixture: dict):
    assert fixture["states"] == list(range(len(fixture["states"])))
    assert fixture["controls"] == list(range(len(fixture["controls"])))
    targets, offsets = array("i"), array("q", [0])
    for xi in fixture["states"]:
        for s in fixture["controls"]:
            succ = sorted(toy_successors(xi, s, fixture))
            if not succ:
                raise ValueError(f"No successor for {(xi, s)}")
            targets.extend(succ)
            offsets.append(len(targets))
    return np.frombuffer(offsets, dtype=np.int64), np.frombuffer(targets, dtype=np.int32)


def robot_to_csr(grid: UniformStateGrid, controls: ControlGrid, model: RealModel, progress: int = 0):
    """Builds g from abstraction's over-approximation (reachable_set + iter_intersecting_cells)."""
    targets, offsets = array("i"), array("q", [0])
    for xi in range(grid.n_states):
        if progress and xi % progress == 0:
            print(f"  transitions: state {xi}/{grid.n_states}", flush=True)
        for s in controls.iter_control_ids():
            if xi == OUTSIDE_STATE:
                succ = {OUTSIDE_STATE}                      # absorbing
            else:
                rs = reachable_set(xi, s, grid, controls, model)
                succ = set()
                for box in rs.boxes:
                    succ.update(grid.iter_intersecting_cells(box))
                if rs.outside_possible:                     # keep the exit flag
                    succ.add(OUTSIDE_STATE)
            if not succ:
                raise ValueError(f"Empty successor set for {(xi, s)}")
            targets.extend(sorted(succ))
            offsets.append(len(targets))
    return np.frombuffer(offsets, dtype=np.int64), np.frombuffer(targets, dtype=np.int32)


# --------------------------------------------------------------------------------------
# 4. Synthesis: reachability (algorithm 2) on the product (xi, psi)
# --------------------------------------------------------------------------------------
class _H2:
    """h2[(psi, xi)] -> list of allowed control IDs (Python ints)."""

    def __init__(self, allowed: np.ndarray):
        self.allowed = allowed

    def __getitem__(self, key):
        psi, xi = key
        return np.flatnonzero(self.allowed[psi, xi]).tolist()


class Controller:
    def __init__(self, aut: Automate, labels: np.ndarray, allowed: np.ndarray,
                 Xi0: np.ndarray, rank: np.ndarray):
        self.aut, self.labels, self.allowed, self.Xi0, self.rank = aut, labels, allowed, Xi0, rank
        self.delta_tab = aut.table(LABELS)
        self.h2 = _H2(allowed)
        self._xi0_set = set(int(x) for x in Xi0)

    def L(self, xi: int) -> str:
        return LABELS[self.labels[xi]]

    def h1(self, psi: int, xi: int) -> int:
        return int(self.delta_tab[psi, self.labels[xi]])

    def initial_memory(self, xi: int) -> int:
        return self.h1(self.aut.q0, xi)

    def is_done(self, psi: int) -> bool:
        return psi in self.aut.F

    def is_winning_start(self, xi: int) -> bool:
        return xi in self._xi0_set


def synthesize(offsets, targets, labels, aut: Automate, n_states: int, n_controls: int,
               verbose: bool = True) -> Controller:
    nQ = len(aut.Q)
    delta_tab = aut.table(LABELS)
    starts = offsets[:-1]
    lab_t = labels[targets]                                  # label of every successor

    W = np.zeros((nQ, n_states), dtype=bool)                 # winning (psi, xi) pairs
    rank = np.full((nQ, n_states), -1, dtype=np.int32)
    allowed = np.zeros((nQ, n_states, n_controls), dtype=bool)
    for f in aut.F:                                          # target: Xi x Qf
        W[f], rank[f], allowed[f] = True, 0, True

    k = 0
    while True:
        k += 1
        updates = []
        for q in aut.Q:
            if q in aut.F:
                continue
            ok = W[delta_tab[q][lab_t], targets]             # successor (xi', delta(q, L(xi'))) winning?
            good = np.logical_and.reduceat(ok, starts).reshape(n_states, n_controls)
            newly = good.any(axis=1) & ~W[q]
            if newly.any():
                updates.append((q, newly, good))
        if not updates:
            break                                            # fixed point
        for q, newly, good in updates:                       # applied after all psi: uses previous W
            W[q] |= newly
            rank[q, newly] = k
            allowed[q, newly] = good[newly]                  # only controls whose successors have lower rank
    if verbose:
        print(f"synthesis: fixed point after {k - 1} iterations")

    psi0 = delta_tab[aut.q0][labels]
    Xi0 = np.flatnonzero(W[psi0, np.arange(n_states)])
    return Controller(aut, labels, allowed, Xi0, rank)


def build_robot_controller(grid, controls, model, aut: Automate | None = None, progress: int = 0):
    """Entry point for the integration: returns (controller, offsets, targets)."""
    aut = aut or automate_exemple()
    labels = build_labels(grid)
    t0 = time.time()
    offsets, targets = robot_to_csr(grid, controls, model, progress)
    print(f"transitions built in {time.time() - t0:.1f}s ({len(targets)} entries)")
    ctrl = synthesize(offsets, targets, labels, aut, grid.n_states, controls.n_controls)
    return ctrl, offsets, targets


# --------------------------------------------------------------------------------------
# 5. Validation
# --------------------------------------------------------------------------------------
def validate_toy() -> Controller:
    fx = load_toy_model()
    aut = automate_exemple()
    offsets, targets = toy_to_csr(fx)
    ctrl = synthesize(offsets, targets, toy_labels(fx), aut, len(fx["states"]), len(fx["controls"]))

    # Expected values worked out by hand from the toy transitions.
    assert set(ctrl.Xi0.tolist()) == {1, 2, 3}, ctrl.Xi0
    assert set(fx["initial_states"]) <= set(ctrl.Xi0.tolist())
    assert ctrl.h2[(0, 1)] == [0]            # state 1: control 1 reaches R4, only control 0 is safe
    assert ctrl.h2[(1, 2)] == [0]            # in R1 (psi=1): control 0 goes to 4 then R3
    assert ctrl.h2[(2, 3)] == [1]            # in R2 (psi=2): control 0 may reach R4, only 1 is safe
    assert ctrl.rank[0, 1] == 3

    rng = random.Random(0)                   # worst-case style simulation of the toy
    for x0 in ctrl.Xi0.tolist():
        for _ in range(200):
            xi, psi = x0, ctrl.initial_memory(x0)
            for _ in range(20):
                if ctrl.is_done(psi):
                    break
                s = rng.choice(ctrl.h2[(psi, xi)])
                xi = rng.choice(sorted(toy_successors(xi, s, fx)))
                psi = ctrl.h1(psi, xi)
            assert ctrl.is_done(psi), (x0, xi, psi)
    print("toy model: OK (Xi0 =", ctrl.Xi0.tolist(), ")")
    return ctrl


def check_soundness(grid, controls, model, offsets, targets, n_samples=2000, seed=0) -> int:
    """Theorem 1: the real successor cell must belong to g. A failure points at abstraction's part."""
    rng = np.random.default_rng(seed)
    cfg, nc, bad = model.config, controls.n_controls, 0
    for _ in range(n_samples):
        xi, s = int(rng.integers(1, grid.n_states)), int(rng.integers(nc))
        b = grid.cell_bounds(xi)
        x = tuple(rng.uniform(b.lower, b.upper))
        w = tuple(rng.uniform(cfg.disturbance_lower, cfg.disturbance_upper))
        nxt = grid.q(model.step(x, controls.p(s), w))
        p = xi * nc + s
        if nxt not in targets[offsets[p]:offsets[p + 1]]:
            bad += 1
    return bad


def simulate_real(x0, ctrl: Controller, grid, controls, model, rng, T: int = 500) -> bool:
    xi = grid.q(x0)
    if not ctrl.is_winning_start(xi):
        return False
    psi, x, cfg = ctrl.initial_memory(xi), tuple(x0), model.config
    for _ in range(T):
        if ctrl.is_done(psi):
            return True
        cmds = ctrl.h2[(psi, xi)]
        if not cmds:
            return False
        u = controls.p(int(cmds[rng.integers(len(cmds))]))
        w = tuple(rng.uniform(cfg.disturbance_lower, cfg.disturbance_upper))
        x = model.step(x, u, w)
        xi = grid.q(x)
        psi = ctrl.h1(psi, xi)
    return ctrl.is_done(psi)


def run_robot(config_fn, n_runs: int = 200) -> None:
    robot_cfg, grid_cfg = config_fn()
    grid = UniformStateGrid(robot_cfg, grid_cfg)
    controls, model = ControlGrid(robot_cfg, grid_cfg), RealModel(robot_cfg)
    print(f"{grid.n_cells} cells, {controls.n_controls} controls")

    ctrl, offsets, targets = build_robot_controller(grid, controls, model, progress=max(1, grid.n_states // 10))
    counts = {l: int((ctrl.labels == i).sum()) for i, l in enumerate(LABELS)}
    print("label counts:", counts)
    for r in ("R1", "R2", "R3"):
        if counts[r] == 0:
            print(f"WARNING: no cell labeled {r}: the discretization is too coarse for that region")
    print(len(ctrl.Xi0), "winning initial cells")
    if len(ctrl.Xi0) == 0:
        print("Xi0 is empty: refine the grid (remark 1) before suspecting the synthesis.")
        return
    print("soundness violations (abstraction):", check_soundness(grid, controls, model, offsets, targets))
    rng = np.random.default_rng(1)
    runs = []
    for xi in rng.choice(ctrl.Xi0, size=min(n_runs, len(ctrl.Xi0)), replace=False):
        b = grid.cell_bounds(int(xi))
        runs.append(simulate_real(rng.uniform(b.lower, b.upper), ctrl, grid, controls, model, rng))
    print("closed-loop success rate on the real model:", float(np.mean(runs)))


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", choices=["toy", "demo", "paper"], default="toy")
    mode = ap.parse_args().mode
    validate_toy()
    if mode == "demo":
        run_robot(demo_config)
    elif mode == "paper":
        run_robot(paper_config)


if __name__ == "__main__":
    main()