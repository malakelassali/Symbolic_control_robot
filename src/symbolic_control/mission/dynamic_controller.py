"""mission B3/B4: command choice and dynamic memory update.

Use the controller built by vectorized's original ``mission_controller.py``.
Do not update memory twice for the same robot observation.
"""
from __future__ import annotations


def choose_control(controller, psi: int, xi: int) -> int | None:
    """Deterministic selection among winning controls; None if finished/impossible."""
    if controller.is_done(psi):
        return None
    commands = controller.h2[(psi, xi)]
    return int(commands[0]) if commands else None


def controller_step(controller, psi_prev: int, xi: int):
    """Update memory for the NEW observation xi, then choose a command."""
    psi = controller.h1(psi_prev, xi)
    return psi, choose_control(controller, psi, xi)


def choose_verified_control(controller, psi: int, xi: int, successors):
    """Choose an h2 control, checking its robust progress through symbolic's g.

    ``successors(xi, sigma)`` must be the SAME original symbolic relation used
    for synthesis. A checked command must send *every* possible successor to a
    winning product state of strictly smaller rank. This does not create new
    winning states; it validates a command in the already synthesized domain.
    """
    sigma = choose_control(controller, psi, xi)
    if sigma is None:
        return None
    rank_now = int(controller.rank[psi, xi])
    if rank_now <= 0:
        raise AssertionError("Command selected outside a positive-rank winning state")
    possible = tuple(successors(xi, sigma))
    if not possible:
        raise AssertionError("An admissible control cannot have an empty successor set")
    for xi_next in possible:
        # Use Python integer IDs: abstraction's API rejects numpy integer IDs.
        xi_next = int(xi_next)
        psi_next = controller.h1(psi, xi_next)
        if int(controller.rank[psi_next, xi_next]) < 0 or int(controller.rank[psi_next, xi_next]) >= rank_now:
            raise AssertionError(f"Non-progressing successor {xi_next} for control {sigma}")
    return sigma
