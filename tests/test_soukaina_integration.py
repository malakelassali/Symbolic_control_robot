"""Group 3 tests against Group 1 starter, Group 2 solver, Aya draft."""
import unittest

from tests._support import ROOT  # source path registered by existing suite
from examples.soukaina_integration import main


class SoukainaIntegrationTests(unittest.TestCase):
    def test_toy_and_sampled_robot_transitions(self):
        main()
