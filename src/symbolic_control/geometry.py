"""Closed boxes and the robot's periodic heading convention."""

from dataclasses import dataclass
from math import isfinite, pi
from typing import Iterable


def as_vector(values: Iterable[float], dimension: int | None = None,
              name: str = "vector") -> tuple[float, ...]:
    """Normalize a finite numeric vector; reject malformed input explicitly."""
    if isinstance(values, (str, bytes)):
        raise ValueError(f"{name} must be a sequence of numbers")
    try:
        result = tuple(float(value) for value in values)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f"{name} must be a sequence of finite numbers") from exc
    if not result or (dimension is not None and len(result) != dimension):
        raise ValueError(f"{name} must have {dimension or 'a positive number of'} components")
    if not all(isfinite(value) for value in result):
        raise ValueError(f"{name} must contain only finite numbers")
    return result


@dataclass(frozen=True)
class Box:
    """A closed axis-aligned box; zero-width dimensions are permitted."""

    lower: tuple[float, ...]
    upper: tuple[float, ...]

    def __post_init__(self) -> None:
        lower = as_vector(self.lower, name="lower bounds")
        upper = as_vector(self.upper, len(lower), "upper bounds")
        if any(lo > hi for lo, hi in zip(lower, upper)):
            raise ValueError("Box lower bounds must not exceed upper bounds")
        object.__setattr__(self, "lower", lower)
        object.__setattr__(self, "upper", upper)

    @property
    def dimension(self) -> int:
        return len(self.lower)

    @property
    def center(self) -> tuple[float, ...]:
        return tuple(lo + (hi - lo) / 2 for lo, hi in zip(self.lower, self.upper))

    @property
    def radius(self) -> tuple[float, ...]:
        return tuple((hi - lo) / 2 for lo, hi in zip(self.lower, self.upper))

    def contains(self, point: Iterable[float]) -> bool:
        point = as_vector(point, self.dimension, "point")
        return all(lo <= value <= hi for lo, value, hi in zip(self.lower, point, self.upper))

    def intersects(self, other: "Box") -> bool:
        self._check_dimension(other)
        return all(a <= d and c <= b for a, b, c, d in
                   zip(self.lower, self.upper, other.lower, other.upper))

    def is_subset_of(self, other: "Box") -> bool:
        self._check_dimension(other)
        return all(c <= a and b <= d for a, b, c, d in
                   zip(self.lower, self.upper, other.lower, other.upper))

    def _check_dimension(self, other: "Box") -> None:
        if not isinstance(other, Box) or other.dimension != self.dimension:
            raise ValueError("Boxes must have the same dimension")


def wrap_angle(theta: float) -> float:
    """Map a finite heading to [-pi, pi), preserving points already inside."""
    theta = as_vector((theta,), 1, "heading")[0]
    if -pi <= theta < pi:
        return theta
    return ((theta + pi) % (2 * pi)) - pi


def split_angle_box(lifted_box: Box) -> tuple[Box, ...]:
    """Map a 3D box onto the circle, retaining exact seam endpoint aliases.

    Returned boxes have closed angular bounds in [-pi, pi]. A +pi endpoint
    is also represented at -pi, so ordinary canonical point membership works.
    """
    if lifted_box.dimension != 3:
        raise ValueError("An angular robot box must have three dimensions")
    lo, hi = lifted_box.lower[2], lifted_box.upper[2]

    def with_angles(a: float, b: float) -> Box:
        return Box(lifted_box.lower[:2] + (a,), lifted_box.upper[:2] + (b,))

    width = hi - lo
    if width >= 2 * pi:
        return (with_angles(-pi, pi),)
    if width == 0:
        angle = wrap_angle(lo)
        return (with_angles(angle, angle),)
    # Normalize both original endpoints, rather than reconstructing the upper
    # endpoint as start+width (which can lose an exact seam contact to rounding).
    start, end = wrap_angle(lo), wrap_angle(hi)
    if start < end:
        return (with_angles(start, end),)
    if start == end:
        # A positive interval whose normalized endpoints collapse numerically
        # is conservatively treated as a full turn.
        return (with_angles(-pi, pi),)
    return (with_angles(start, pi), with_angles(-pi, end))


@dataclass(frozen=True)
class ReachableSet:
    """A union of canonical robot boxes and a conservative workspace-exit flag."""

    boxes: tuple[Box, ...]
    outside_possible: bool

    def __post_init__(self) -> None:
        boxes = tuple(self.boxes)
        if not boxes or any(not isinstance(box, Box) or box.dimension != 3 for box in boxes):
            raise ValueError("A reachable set needs at least one three-dimensional box")
        if any(box.lower[2] < -pi or box.upper[2] > pi for box in boxes):
            raise ValueError("Reachable-set headings must be canonical closed intervals")
        if type(self.outside_possible) is not bool:
            raise ValueError("outside_possible must be a boolean")
        object.__setattr__(self, "boxes", boxes)

    def contains(self, state: Iterable[float]) -> bool:
        x, y, theta = as_vector(state, 3, "state")
        theta = wrap_angle(theta)
        point = (x, y, theta)
        if any(box.contains(point) for box in self.boxes):
            return True
        # Closed +pi and -pi are the same point on the circle.
        return theta == -pi and any(box.contains((x, y, pi)) for box in self.boxes)
