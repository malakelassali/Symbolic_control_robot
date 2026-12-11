import unittest

from tests import _support
from examples.transition_examples import load_toy_model, toy_successors
from symbolic_control import synthesize_safety_controller


class SafetyControllerTests(unittest.TestCase):

    def test_toy_safety_domain_and_controls(self):
        fixture = load_toy_model()

        domain, controller = synthesize_safety_controller(
            fixture["states"],
            fixture["controls"],
            fixture["safe_states"],
            lambda xi, sigma: toy_successors(xi, sigma, fixture),
        )

        self.assertEqual(domain, {1, 2, 3, 4, 5})

        self.assertEqual(controller[1], {0})
        self.assertEqual(controller[2], {0, 1})
        self.assertEqual(controller[3], {1})
        self.assertEqual(controller[4], {0})
        self.assertEqual(controller[5], {0, 1})

    def test_empty_successor_set_is_not_a_safe_action(self):
        def successors(xi, sigma):
            return frozenset()

        domain, controller = synthesize_safety_controller(
            states={1},
            controls={0},
            safe_states={1},
            successors=successors,
        )

        self.assertEqual(domain, frozenset())
        self.assertEqual(controller, {})


if __name__ == "__main__":
    unittest.main()