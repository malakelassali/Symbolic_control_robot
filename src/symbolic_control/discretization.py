"""Stable integer state/control IDs, unique point lookup and closed-cell queries."""

from bisect import bisect_left, bisect_right
from itertools import product
from math import pi, prod
from typing import Iterable, Iterator

from .config import OUTSIDE_STATE, GridConfig, RobotConfig
from .geometry import Box, as_vector, split_angle_box, wrap_angle


def _integer(value: int, lower: int, upper: int, name: str) -> int:
    if type(value) is not int or not lower <= value <= upper:
        raise ValueError(f"{name} must be an integer in [{lower}, {upper}]")
    return value


def _edges(lower: float, upper: float, count: int) -> tuple[float, ...]:
    return tuple(lower + (upper - lower) * i / count for i in range(count)) + (upper,)


class UniformStateGrid:
    def __init__(self, robot_config: RobotConfig, grid_config: GridConfig):
        self.robot_config = robot_config
        self.grid_config = grid_config
        self.counts = grid_config.state_counts
        self.edges = tuple(_edges(lo, hi, n) for lo, hi, n in
                           zip(robot_config.state_lower, robot_config.state_upper, self.counts))
        self.n_cells = prod(self.counts)
        self.n_states = self.n_cells + 1

    def iter_state_ids(self) -> range:
        """Interior IDs only; the outside state has no finite cell box."""
        return range(1, self.n_cells + 1)

    def indices_to_id(self, indices: Iterable[int]) -> int:
        try:
            indices = tuple(indices)
        except TypeError as exc:
            raise ValueError("Expected three cell indices") from exc
        if len(indices) != 3:
            raise ValueError("Expected three cell indices")
        ix, iy, itheta = (_integer(i, 0, n - 1, "cell index") for i, n in zip(indices, self.counts))
        _, ny, ntheta = self.counts
        return 1 + ((ix * ny + iy) * ntheta + itheta)

    def id_to_indices(self, xi: int) -> tuple[int, int, int]:
        _integer(xi, 1, self.n_cells, "interior state ID")
        _, ny, ntheta = self.counts
        spatial, itheta = divmod(xi - 1, ntheta)
        ix, iy = divmod(spatial, ny)
        return ix, iy, itheta

    def q(self, x: Iterable[float]) -> int:
        px, py, theta = as_vector(x, 3, "state")
        cfg = self.robot_config
        if any(value < cfg.state_lower[d] or value > cfg.state_upper[d]
               for d, value in enumerate((px, py))):
            return OUTSIDE_STATE
        point = (px, py, wrap_angle(theta))
        indices = []
        for dimension, value in enumerate(point):
            if dimension < 2 and value == self.edges[dimension][-1]:
                index = self.counts[dimension] - 1
            else:
                index = bisect_right(self.edges[dimension], value) - 1
            indices.append(index)
        return self.indices_to_id(indices)

    def cell_bounds(self, xi: int) -> Box:
        indices = self.id_to_indices(xi)
        return Box(tuple(edges[i] for edges, i in zip(self.edges, indices)),
                   tuple(edges[i + 1] for edges, i in zip(self.edges, indices)))

    def cell_center(self, xi: int) -> tuple[float, ...]:
        return self.cell_bounds(xi).center

    @staticmethod
    def _overlap_indices(edges: tuple[float, ...], lo: float, hi: float) -> range:
        if hi < edges[0] or lo > edges[-1]:
            return range(0)
        # Include both closed cells when an enclosure touches an internal edge.
        first = max(0, bisect_left(edges, lo) - 1)
        last = min(len(edges) - 2, bisect_right(edges, hi) - 1)
        return range(first, last + 1)

    def iter_intersecting_cells(self, box: Box) -> Iterator[int]:
        """Enumerate interior cell closures intersecting a box on the circle.

        The box may extend outside the positional domain. Such portions do not
        produce interior IDs; the caller must separately retain the exit flag.
        """
        if box.dimension != 3:
            raise ValueError("A robot query box must have three dimensions")
        x_indices = self._overlap_indices(self.edges[0], box.lower[0], box.upper[0])
        y_indices = self._overlap_indices(self.edges[1], box.lower[1], box.upper[1])
        angular_indices = set()
        for segment in split_angle_box(box):
            angular_indices.update(self._overlap_indices(
                self.edges[2], segment.lower[2], segment.upper[2]))
            # The last and first cell closures both contain the circular seam.
            if segment.lower[2] == -pi:
                angular_indices.add(self.counts[2] - 1)
            if segment.upper[2] == pi:
                angular_indices.add(0)
        for indices in product(x_indices, y_indices, sorted(angular_indices)):
            yield self.indices_to_id(indices)


class ControlGrid:
    def __init__(self, robot_config: RobotConfig, grid_config: GridConfig):
        self.robot_config = robot_config
        self.grid_config = grid_config
        values = []
        for lo, hi, n in zip(robot_config.control_lower, robot_config.control_upper,
                             grid_config.control_counts):
            values.append(((lo + hi) / 2,) if n == 1 else _edges(lo, hi, n - 1))
        self.v_values, self.omega_values = values
        self.n_controls = prod(grid_config.control_counts)

    def iter_control_ids(self) -> range:
        return range(self.n_controls)

    def p(self, sigma: int) -> tuple[float, float]:
        _integer(sigma, 0, self.n_controls - 1, "control ID")
        iv, iomega = divmod(sigma, len(self.omega_values))
        return self.v_values[iv], self.omega_values[iomega]
