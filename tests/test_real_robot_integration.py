"""Integration regression: symbolic's unchanged robust solver vs vectorized on real robot data."""
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'src'))

from symbolic_control import paper_config, UniformStateGrid, ControlGrid, RealModel
from paper_experiment import verify_real_robot_solver


class RealRobotCompatibilityTest(unittest.TestCase):
    def test_original_symbolic_reachability_agrees_with_vectorized_on_real_subgraph(self):
        robot_cfg, grid_cfg = paper_config()
        grid = UniformStateGrid(robot_cfg, grid_cfg)
        controls = ControlGrid(robot_cfg, grid_cfg)
        model = RealModel(robot_cfg)
        verify_real_robot_solver(grid, controls, model)


if __name__ == '__main__':
    unittest.main()
