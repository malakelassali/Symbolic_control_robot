"""Reachability-controller synthesis for a finite symbolic transition system."""

from collections.abc import Callable, Iterable

SuccessorFunction = Callable[[int, int], frozenset[int]]


def synthesize_reachability_controller(
    states: Iterable[int],
    controls: Iterable[int],
    target_states: Iterable[int],
    successors: SuccessorFunction,
) -> tuple[
    frozenset[int],
    dict[int, frozenset[int]],
    dict[int, int],
]:
    """Compute the reachability domain, progress controls, and progress ranks.

    This implements the reachability controller algorithm from the paper:

        R_0 = Q_a
        R_{k+1} = Q_a union Pre(R_k)

    A newly added state receives rank k+1 and only controls whose nonempty
    successor set is wholly contained in R_k.  Therefore every selected
    control forces the symbolic state into an earlier layer, as required by
    Theorem 4, and the target is reached in finitely many steps.

    Target states have rank 0.  No controller action is required after the
    reachability objective has already been satisfied, so target states are
    not included in the returned controller mapping.
    """
    state_set = set(states)
    control_ids = tuple(controls)
    target = set(target_states)

    if not target <= state_set:
        raise ValueError("target_states must be a subset of states")
    
    current = set(target)
    rank = {xi: 0 for xi in target}
    controller: dict[int, frozenset[int]] = {}
    k = 0

    while True:
        newly_reached: dict[int, frozenset[int]] = {}

        for xi in state_set - current:
            valid_controls = set()

            for sigma in control_ids:
                next_states = frozenset(successors(xi, sigma))
                if next_states and next_states <= current:
                    valid_controls.add(sigma)

            if valid_controls:
                newly_reached[xi] = frozenset(valid_controls)

        if not newly_reached:
            break

        k += 1
        for xi, valid_controls in newly_reached.items():
            current.add(xi)
            rank[xi] = k
            controller[xi] = valid_controls

    return frozenset(current), controller, rank

