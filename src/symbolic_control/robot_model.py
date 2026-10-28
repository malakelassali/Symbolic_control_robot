"""The paper's discrete unicycle model; no sampling or random noise here."""

from math import cos, sin
from typing import Iterable

from .config import RobotConfig
from .geometry import Box, as_vector, wrap_angle


class UnicycleModel:
    def __init__(self, config: RobotConfig):
        self.config = config
        self._controls = Box(config.control_lower, config.control_upper)
        self._disturbances = Box(config.disturbance_lower, config.disturbance_upper)

    def valid_control(self, u: Iterable[float]) -> bool:
        try:
            return self._controls.contains(u)
        except ValueError:
            return False

    def valid_disturbance(self, w: Iterable[float]) -> bool:
        try:
            return self._disturbances.contains(w)
        except ValueError:
            return False

    def step_unwrapped(self, x: Iterable[float], u: Iterable[float],
                       w: Iterable[float]) -> tuple[float, float, float]:
        px, py, theta = as_vector(x, 3, "state")
        control = as_vector(u, 2, "control")
        disturbance = as_vector(w, 3, "disturbance")
        if not self.valid_control(control):
            raise ValueError("Control is outside the allowed input bounds")
        if not self.valid_disturbance(disturbance):
            raise ValueError("Disturbance is outside the allowed disturbance bounds")
        v, omega = control
        wx, wy, wtheta = disturbance
        tau = self.config.tau
        # All components use the same old state, including its old heading.
        result = (px + tau * (v * cos(theta) + wx),
                  py + tau * (v * sin(theta) + wy),
                  theta + tau * (omega + wtheta))
        return as_vector(result, 3, "successor")

    def step(self, x: Iterable[float], u: Iterable[float],
             w: Iterable[float]) -> tuple[float, float, float]:
        px, py, theta = self.step_unwrapped(x, u, w)
        return px, py, wrap_angle(theta)
