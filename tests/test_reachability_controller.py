import unittest

from tests import _support
from examples.transition_examples import load_toy_model, toy_successors
from symbolic_control import synthesize_reachability_controller


class ReachabilityControllerTests(unittest.TestCase):

    def test_toy_reachability_domain_controls_and_ranks(self):
        fixture = load_toy_model()

        domain, controller, rank = synthesize_reachability_controller(
            fixture["states"],
            fixture["controls"],
            fixture["target_states"],
            lambda xi, sigma: toy_successors(xi, sigma, fixture),
        )

        self.assertEqual(domain, {1, 2, 3, 4, 5})

        self.assertEqual(
            rank,
            {
                5: 0,
                4: 1,
                2: 2,
                3: 2,
                1: 3,
            },
        )

        self.assertEqual(controller[4], {0})
        self.assertEqual(controller[2], {0})
        self.assertEqual(controller[3], {1})
        self.assertEqual(controller[1], {0})

        self.assertNotIn(5, controller)

    def test_each_selected_action_strictly_decreases_rank(self):
        fixture = load_toy_model()

        domain, controller, rank = synthesize_reachability_controller(
            fixture["states"],
            fixture["controls"],
            fixture["target_states"],
            lambda xi, sigma: toy_successors(xi, sigma, fixture),
        )

        for xi, valid_controls in controller.items():
            for sigma in valid_controls:
                next_states = toy_successors(xi, sigma, fixture)

                self.assertTrue(next_states)

                self.assertTrue(
                    all(
                        rank[next_xi] < rank[xi]
                        for next_xi in next_states
                    )
                )

    def test_empty_successor_set_does_not_make_a_state_reachable(self):
        def successors(xi, sigma):
            if xi == 2:
                return frozenset({2})

            return frozenset()

        domain, controller, rank = synthesize_reachability_controller(
            states={1, 2},
            controls={0},
            target_states={2},
            successors=successors,
        )

        self.assertEqual(domain, {2})
        self.assertEqual(controller, {})
        self.assertEqual(rank, {2: 0})


if __name__ == "__main__":
    unittest.main()