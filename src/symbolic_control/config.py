"""A zero-speed starter profile and an explicit paper-reference profile."""

from dataclasses import dataclass
from math import isfinite, pi

from .geometry import as_vector


OUTSIDE_STATE = 0


@dataclass(frozen=True)
class RobotConfig:
    tau: float = 1.0
    state_lower: tuple[float, float, float] = (0.0, 0.0, -pi)
    state_upper: tuple[float, float, float] = (10.0, 10.0, pi)
    control_lower: tuple[float, float] = (0.0, -1.0)
    control_upper: tuple[float, float] = (1.0, 1.0)
    disturbance_lower: tuple[float, float, float] = (-0.05, -0.05, -0.05)
    disturbance_upper: tuple[float, float, float] = (0.05, 0.05, 0.05)

    def __post_init__(self) -> None:
        try:
            tau = float(self.tau)
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError("tau must be a positive finite number") from exc
        if not isfinite(tau) or tau <= 0:
            raise ValueError("tau must be a positive finite number")
        object.__setattr__(self, "tau", tau)
        for stem, dimension in (("state", 3), ("control", 2), ("disturbance", 3)):
            lower = as_vector(getattr(self, stem + "_lower"), dimension, stem + " lower bounds")
            upper = as_vector(getattr(self, stem + "_upper"), dimension, stem + " upper bounds")
            if any(lo > hi or (stem == "state" and lo == hi) for lo, hi in zip(lower, upper)):
                raise ValueError(f"Invalid {stem} bounds")
            object.__setattr__(self, stem + "_lower", lower)
            object.__setattr__(self, stem + "_upper", upper)
        if self.state_lower[2] != -pi or self.state_upper[2] != pi:
            raise ValueError("This robot interface uses heading bounds (-pi, pi)")


@dataclass(frozen=True)
class GridConfig:
    state_counts: tuple[int, int, int] = (100, 100, 30)
    control_counts: tuple[int, int] = (3, 5)

    def __post_init__(self) -> None:
        for name, dimension in (("state_counts", 3), ("control_counts", 2)):
            try:
                counts = tuple(getattr(self, name))
            except TypeError as exc:
                raise ValueError(f"{name} must contain {dimension} positive integers") from exc
            if len(counts) != dimension or any(type(n) is not int or n <= 0 for n in counts):
                raise ValueError(f"{name} must contain {dimension} positive integers")
            object.__setattr__(self, name, counts)


def paper_config() -> tuple[RobotConfig, GridConfig]:
    """Preserve the paper's positive minimum speed and full grid resolution."""
    return RobotConfig(control_lower=(0.25, -1.0)), GridConfig()


def demo_config() -> tuple[RobotConfig, GridConfig]:
    """Coarse starter grid (4,800 cells), allowing zero commanded speed."""
    return RobotConfig(), GridConfig(state_counts=(20, 20, 12))
