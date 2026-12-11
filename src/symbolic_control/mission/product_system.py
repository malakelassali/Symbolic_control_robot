"""mission B1/B2: finite product and reuse of symbolic's reachability solver.

The product state is (xi, psi).  The externally exposed command map follows
vectorized's convention: h2[(psi, xi)] -> list of admissible control IDs.
"""
from __future__ import annotations

from symbolic_control.reachability_controller import synthesize_reachability_controller


def product_states(Xi, Q):
    """Build product states for a SMALL graph (do not use for the 300k-state paper grid)."""
    return {(xi, psi) for xi in Xi for psi in Q}


def product_successors(xi, psi, sigma, g, L, aut):
    """All (xi', psi') with xi' in g(xi,sigma), psi'=delta(psi,L(xi'))."""
    return frozenset((xi_next, aut.step(psi, L(xi_next)))
                     for xi_next in g(xi, sigma))


def synthesize_product(Xi, Sigma, aut, g, L):
    """Reuse symbolic Algorithm 2 on a small product (toy/testing only).

    Returns (domain, h2, Xi0, rank). ``rank`` keys are (xi,psi);
    ``h2`` keys are (psi,xi) to match vectorized's controller interface.
    """
    Xi = tuple(Xi)
    Sigma = tuple(Sigma)
    states = product_states(Xi, aut.Q)
    targets = {(xi, psi) for xi in Xi for psi in aut.F}

    def successor(z, sigma):
        xi, psi = z
        return product_successors(xi, psi, sigma, g, L, aut)

    domain, mapping, rank = synthesize_reachability_controller(
        states, Sigma, targets, successor
    )
    h2 = {(psi, xi): sorted(commands)
          for (xi, psi), commands in mapping.items()}
    Xi0 = {xi for xi in Xi if (xi, aut.step(aut.q0, L(xi))) in domain}
    return domain, h2, Xi0, rank


def build_transition_csr(n_states, n_controls, successors):
    """B2: compact CSR robot graph from symbolic's EXISTING g(xi,sigma).

    The enumeration follows the shared handoff: states 0..n_states-1,
    controls 0..n_controls-1, including absorbing outside state 0. This is
    usable with vectorized's ``synthesize`` without creating a product-state list.

    For a very large paper grid, generating all pairs is still expensive.
    """
    from array import array
    import numpy as np

    targets = array('i')
    offsets = array('q', [0])
    for xi in range(n_states):
        for sigma in range(n_controls):
            nxt = sorted(set(int(y) for y in successors(xi, sigma)))
            if not nxt:
                raise ValueError(f"Empty successor set for {(xi, sigma)}")
            if nxt[0] < 0 or nxt[-1] >= n_states:
                raise ValueError(f"Invalid next state for {(xi, sigma)}")
            targets.extend(nxt)
            offsets.append(len(targets))
    return (np.frombuffer(offsets, dtype=np.int64),
            np.frombuffer(targets, dtype=np.int32))
