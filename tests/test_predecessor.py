import unittest

from tests import _support
from examples.transition_examples import load_toy_model, toy_successors
from symbolic_control.synthesis.predecessor import predecessor


class PredecessorTests(unittest.TestCase):
    def test_target_predecessors(self):
        fixture = load_toy_model()

        def successors(state, control):
            return toy_successors(state, control, fixture)

        result = predecessor(
            fixture["states"],
            fixture["controls"],
            successors,
            {5},
        )

        self.assertEqual(result, {4, 5})

    def test_mixed_successors_are_rejected(self):
        result = predecessor(
            states=[3],
            controls=[0],
            successors=lambda state, control: {4, 6},
            target_states={4},
        )

        self.assertEqual(result, set())

    def test_empty_successors_are_rejected(self):
        result = predecessor(
            states=[1],
            controls=[0],
            successors=lambda state, control: set(),
            target_states={5},
        )

        self.assertEqual(result, set())


if __name__ == "__main__":
    unittest.main()