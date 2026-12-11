"""Check mission against the shared starter and symbolic's actual solver.

Run: python examples/mission_integration.py
"""
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "src"))

from examples.transition_examples import load_toy_model, make_robot, robot_successors, toy_successors
from examples.region_examples import toy_label, robot_region_info
from examples.mission_controller import (automate_exemple, robot_label, synthesize,
                                       toy_labels, toy_to_csr)
from symbolic_control.mission import (product_successors, synthesize_product,
                                      controller_step, choose_control)


def main():
    fx = load_toy_model()
    aut = automate_exemple()
    g = lambda xi, sigma: toy_successors(xi, sigma, fx)
    L = lambda xi: toy_label(xi, fx)
    domain, h2, Xi0, rank = synthesize_product(
        fx["states"], fx["controls"], aut, g, L)
    offsets, targets = toy_to_csr(fx)
    vectorized = synthesize(offsets, targets, toy_labels(fx), aut,
                     len(fx["states"]), len(fx["controls"]), verbose=False)

    assert Xi0 == set(vectorized.Xi0.tolist())
    for xi in fx["states"]:
        for psi in aut.Q:
            assert ((xi, psi) in domain) == (vectorized.rank[psi, xi] >= 0)
            if (xi, psi) in domain:
                assert rank[(xi, psi)] == int(vectorized.rank[psi, xi])
            if psi not in aut.F:
                assert h2.get((psi, xi), []) == vectorized.h2[(psi, xi)]
            for sigma in fx["controls"]:
                actual = product_successors(xi, psi, sigma, g, L, aut)
                expected = {(y, aut.step(psi, L(y))) for y in g(xi, sigma)}
                assert actual == expected

    assert choose_control(vectorized, vectorized.initial_memory(1), 1) == 0
    psi, sigma = controller_step(vectorized, vectorized.aut.q0, 1)
    assert (psi, sigma) == (0, 0)
    assert choose_control(vectorized, vectorized.h1(0, 6), 6) is None

    model, grid, controls = make_robot("demo")
    for xi, sigma in [(0, 0), (1, 0), (grid.q((4.5, 9.0, 0.0)), 7)]:
        g_real = lambda x, s: robot_successors(x, s, grid=grid, controls=controls, model=model)
        L_real = lambda x: robot_label(x, grid)
        succ = product_successors(xi, aut.q0, sigma, g_real, L_real, aut)
        assert {x for x, psi in succ} == set(g_real(xi, sigma))
        assert all(psi == aut.step(aut.q0, L_real(x)) for x, psi in succ)
    assert robot_region_info(0, grid)["outside"]
    print("symbolic + vectorized + mission integration: PASS")
    print("Toy winning initial states:", sorted(Xi0))
    print("All 70 toy product transitions and 3 real robot transition samples: PASS")


if __name__ == "__main__":
    main()
