"""Integration regression: Group 2's unchanged robust solver vs Aya on real robot data."""
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'src'))

from symbolic_control import paper_config, UniformStateGrid, ControlGrid, RealModel
from soukaina_paper_robust_GROUP2_VERIFIED import verify_group2_solver_with_real_robot


class Group2RealRobotCompatibilityTest(unittest.TestCase):
    def test_original_group2_reachability_agrees_with_aya_on_real_subgraph(self):
        robot_cfg, grid_cfg = paper_config()
        grid = UniformStateGrid(robot_cfg, grid_cfg)
        controls = ControlGrid(robot_cfg, grid_cfg)
        model = RealModel(robot_cfg)
        verify_group2_solver_with_real_robot(grid, controls, model)


if __name__ == '__main__':
    unittest.main()
