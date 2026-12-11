"""Independent finite-product certificate for vectorized's controller (validation, mission).

This verifies the synthesis result against the SAME abstraction/2 transition
relation and vectorized's automaton. It does not change anyone else's algorithms.

A successful certificate proves rank decrease for the *supplied finite graph*,
not numerical soundness of abstraction's continuous reachable-set approximation.
"""
from __future__ import annotations

import numpy as np


def validate_robust_controller(controller, offsets, targets, *, chunk_states=1000):
    """Check winning controls and maximal winning fixed point exhaustively.

    Parameters follow vectorized's CSR layout: pair ID = xi*n_controls + sigma.
    Each successor must be a valid robot-state ID and every pair must have
    a nonempty successor set, as expected in the shared robot contract.

    Returns a compact report. Raises AssertionError for any violation.
    Does not materialize the full product graph or rebuild its transitions.
    """
    ranks = controller.rank
    allowed = controller.allowed
    labels = controller.labels
    delta = controller.delta_tab
    nQ, n_states = ranks.shape
    n_controls = allowed.shape[2]
    assert allowed.shape == (nQ, n_states, n_controls)
    assert labels.shape == (n_states,)
    assert delta.shape[0] == nQ
    assert len(offsets) == n_states * n_controls + 1
    assert int(offsets[0]) == 0 and int(offsets[-1]) == len(targets)
    assert np.all(np.diff(offsets) > 0), "Every (state,control) needs successors"
    assert not np.any((targets < 0) | (targets >= n_states)), "Invalid target ID"
    assert np.all((labels >= 0) & (labels < delta.shape[1])), "Invalid label ID"

    expected_start = np.flatnonzero(
        ranks[delta[controller.aut.q0, labels], np.arange(n_states)] >= 0
    )
    assert np.array_equal(expected_start, controller.Xi0), "Xi0 differs from initial-memory winning set"

    summary = {}
    tested_actions = 0
    for q in controller.aut.Q:
        rank_q = ranks[q]
        nwinning = int(np.count_nonzero(rank_q >= 0))
        summary[f"q{q}"] = {
            "winning": nwinning,
            "rank_counts": {int(k): int(v) for k, v in zip(*np.unique(rank_q[rank_q >= 0], return_counts=True))},
        }
        if q in controller.aut.F:
            assert np.all(rank_q == 0), "Accepting memory state must be rank 0"
            continue
        for i in range(0, n_states, chunk_states):
            end = min(n_states, i + chunk_states)
            pair_begin, pair_end = i * n_controls, end * n_controls
            starts = offsets[pair_begin:pair_end]
            stop = offsets[pair_end]
            # Consecutive CSR pairs have contiguous successor slices.
            tg = targets[int(starts[0]):int(stop)]
            next_q = delta[q, labels[tg]]
            next_rank = ranks[next_q, tg]
            starts_relative = starts - starts[0]
            # Max is -1 if some successor is losing; no numerical probability assumption.
            all_winning = np.logical_and.reduceat(next_rank >= 0, starts_relative)
            maximum_next_rank = np.maximum.reduceat(next_rank, starts_relative)
            all_winning = all_winning.reshape(end-i, n_controls)
            maximum_next_rank = maximum_next_rank.reshape(end-i, n_controls)
            selected = allowed[q, i:end]
            source_rank = rank_q[i:end]
            winning = source_rank >= 0
            losing = ~winning
            # Each controller command must drive *every* successor to an earlier rank.
            bad_winning = selected & (~all_winning | (maximum_next_rank >= source_rank[:, None]))
            if np.any(bad_winning):
                ix, sigma = np.argwhere(bad_winning)[0]
                raise AssertionError(f"Non-progressing allowed control: (xi={i+int(ix)},psi={q},sigma={int(sigma)})")
            if np.any(winning & ~selected.any(axis=1)):
                xi = i + int(np.flatnonzero(winning & ~selected.any(axis=1))[0])
                raise AssertionError(f"Winning non-final state has no command: (xi={xi},psi={q})")
            if np.any(losing & selected.any(axis=1)):
                xi = i + int(np.flatnonzero(losing & selected.any(axis=1))[0])
                raise AssertionError(f"Losing state incorrectly has a command: (xi={xi},psi={q})")
            # Fixed-point check: if ANY action robustly enters the winning set,
            # the source is itself winning; otherwise the fixed point is incomplete.
            if np.any(losing & all_winning.any(axis=1)):
                xi = i + int(np.flatnonzero(losing & all_winning.any(axis=1))[0])
                raise AssertionError(f"Missing winning predecessor: (xi={xi},psi={q})")
            tested_actions += int(selected.sum())
    return {
        "initial_winning": len(controller.Xi0),
        "memory_states": summary,
        "checked_allowed_actions": tested_actions,
        "product_states": n_states * nQ,
        "robot_transition_entries": len(targets),
        "fixed_point_and_rank_checks": "PASS",
        "scope": "finite symbolic model; accepting states end the mission prefix",
    }


def check_successors(offsets, targets, state_controls, *, robot_successors,
                            grid, controls, model):
    """Compare selected CSR edges with symbolic's ORIGINAL on-demand adapter."""
    checked = 0
    for xi, sigma in state_controls:
        xi, sigma = int(xi), int(sigma)
        p = xi * controls.n_controls + sigma
        in_csr = set(int(x) for x in targets[offsets[p]:offsets[p+1]])
        from_g2 = set(robot_successors(xi, sigma, grid=grid, controls=controls, model=model))
        if in_csr != from_g2:
            raise AssertionError(f"Transition mismatch at (xi={xi},sigma={sigma})")
        checked += 1
    return checked
