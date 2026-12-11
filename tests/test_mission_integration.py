"""mission tests against abstraction starter, symbolic solver, vectorized draft."""
import unittest

from tests._support import ROOT  # source path registered by existing suite
from examples.mission_integration import main


class MissionIntegrationTests(unittest.TestCase):
    def test_toy_and_sampled_robot_transitions(self):
        main()
