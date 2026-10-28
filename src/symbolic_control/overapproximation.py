"""Bounded-Jacobian one-step enclosures, evaluated before angular wrapping.

This v0 uses ordinary floats, scale-dependent numerical padding and outward
nextafter calls. Its analytic enclosure is valid in real arithmetic; the float
implementation is a development handoff, not a numerically certified solver.
"""

from math import fsum, inf, nextafter
from typing import Iterable, Iterator

from .discretization import ControlGrid, UniformStateGrid
from .geometry import Box, ReachableSet, as_vector, split_angle_box
from .robot_model import UnicycleModel


NUMERICAL_PADDING = 1e-12


def derivative_bounds(model: UnicycleModel, u: Iterable[float] | None = None):
    """Return componentwise absolute bounds (Dx, Dw); global inputs by default."""
    cfg = model.config
    vmax = max(abs(cfg.control_lower[0]), abs(cfg.control_upper[0]))
    if u is not None:
        u = as_vector(u, 2, "control")
        if not model.valid_control(u):
            raise ValueError("Control is outside the allowed input bounds")
        vmax = abs(u[0])
    tau = cfg.tau
    dx = ((1.0, 0.0, tau * vmax), (0.0, 1.0, tau * vmax), (0.0, 0.0, 1.0))
    dw = ((tau, 0.0, 0.0), (0.0, tau, 0.0), (0.0, 0.0, tau))
    return dx, dw


def reachable_box_unwrapped(cell: Box, u: Iterable[float], model: UnicycleModel) -> Box:
    """Enclose a whole closed source cell and every allowed disturbance."""
    if cell.dimension != 3:
        raise ValueError("A robot cell must have three dimensions")
    disturbances = Box(model.config.disturbance_lower, model.config.disturbance_upper)
    center = model.step_unwrapped(cell.center, u, disturbances.center)
    dx, dw = derivative_bounds(model)
    radii = tuple(fsum(dx[i][j] * cell.radius[j] + dw[i][j] * disturbances.radius[j]
                       for j in range(3)) for i in range(3))
    padding = tuple(NUMERICAL_PADDING * max(1.0, abs(c), r) for c, r in zip(center, radii))
    return Box(tuple(nextafter(c - r - eps, -inf) for c, r, eps in zip(center, radii, padding)),
               tuple(nextafter(c + r + eps, inf) for c, r, eps in zip(center, radii, padding)))


def reachable_set(xi: int, sigma: int, grid: UniformStateGrid,
                  controls: ControlGrid, model: UnicycleModel) -> ReachableSet:
    """Return a canonical box union; xi=0 has no finite enclosure and is rejected."""
    if grid.robot_config != model.config or controls.robot_config != model.config:
        raise ValueError("Model, state grid and input grid must share the same robot configuration")
    if grid.grid_config != controls.grid_config:
        raise ValueError("State and input grids must share the same grid configuration")
    lifted = reachable_box_unwrapped(grid.cell_bounds(xi), controls.p(sigma), model)
    cfg = model.config
    outside = any(lifted.lower[d] < cfg.state_lower[d] or lifted.upper[d] > cfg.state_upper[d]
                  for d in (0, 1))
    return ReachableSet(split_angle_box(lifted), outside)


def iter_reachable_sets(grid: UniformStateGrid, controls: ControlGrid,
                        model: UnicycleModel, state_ids: Iterable[int] | None = None
                        ) -> Iterator[tuple[int, int, ReachableSet]]:
    """Stream requested cell-input pairs instead of allocating a full table."""
    for xi in grid.iter_state_ids() if state_ids is None else state_ids:
        for sigma in controls.iter_input_ids():
            yield xi, sigma, reachable_set(xi, sigma, grid, controls, model)
