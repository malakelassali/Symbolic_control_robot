"""Safety-controller synthesis for a finite symbolic transition system."""

from collections.abc import Callable, Iterable

SuccessorFunction = Callable[[int, int], frozenset[int]]


def synthesize_safety_controller(
    states: Iterable[int],
    controls: Iterable[int],
    safe_states: Iterable[int],
    successors: SuccessorFunction,
) -> tuple[frozenset[int], dict[int, frozenset[int]]]:
    """Compute the maximal safety domain and all safe controls on it.

    This implements the safety controller algorithm from the paper:

        R_0 = Q_s
        R_{k+1} = Q_s intersect Pre(R_k)

    A control is accepted only when its successor set is nonempty and every
    possible successor belongs to the current set. 
    """
    state_set = set(states)
    control_ids = tuple(controls)
    safe = set(safe_states)

    if not safe <= state_set:
        raise ValueError("safe_states must be a subset of states")

    current = set(safe)

    while True:
        next_set = set()

        for xi in safe:
            for sigma in control_ids:
                next_states = frozenset(successors(xi, sigma))
                if next_states and next_states <= current:
                    next_set.add(xi)
                    break

        if next_set == current:
            break

        current = next_set

    controller: dict[int, frozenset[int]] = {}

    for xi in current:
        valid_controls = set()
        for sigma in control_ids:
            next_states = frozenset(successors(xi, sigma))
            if next_states and next_states <= current:
                valid_controls.add(sigma)
        controller[xi] = frozenset(valid_controls)

    return frozenset(current), controller
