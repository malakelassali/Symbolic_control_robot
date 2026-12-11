"""Symbolic control of a mobile robot."""

from .config import OUTSIDE_STATE, GridConfig, RobotConfig, demo_config, paper_config
from .discretization import ControlGrid, UniformStateGrid
from .geometry import Box, ReachableSet, split_angle_box, wrap_angle
from .overapproximation import (
    derivative_bounds, iter_reachable_sets,
    reachable_box_unwrapped, reachable_set
)
from .regions import paper_regions, region_relations
from .robot_model import RealModel
from .reachability_controller import synthesize_reachability_controller
from .safety_controller import synthesize_safety_controller
from .run_trace import RobotRunTrace, save_run_traces
from .zones import RobotZones

__version__ = "0.1.0"

__all__ = [
    "OUTSIDE_STATE", "GridConfig", "RobotConfig",
    "demo_config", "paper_config",
    "ControlGrid", "UniformStateGrid",
    "Box", "ReachableSet", "split_angle_box",
    "wrap_angle", "derivative_bounds",
    "iter_reachable_sets", "reachable_box_unwrapped",
    "reachable_set", "paper_regions", "region_relations",
    "RealModel", "synthesize_safety_controller",
    "synthesize_reachability_controller",
    "RobotRunTrace", "save_run_traces", "RobotZones"
]