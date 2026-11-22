"""Validated four-zone missions, independent of the robot dynamics and grid."""

from dataclasses import dataclass
from hashlib import sha256
import json
from math import pi
from pathlib import Path
from types import MappingProxyType
from typing import Mapping

from .config import RobotConfig
from .geometry import Box, as_vector
from .regions import paper_regions


ZONE_NAMES = ("R1", "R2", "R3", "R4")
ZONE_ROLES = {"R1": "first destination A", "R2": "first destination B",
              "R3": "final goal", "R4": "forbidden zone"}


@dataclass(frozen=True)
class RobotZones:
    """Exactly four disjoint closed rectangles, with unrestricted heading.

    R1/R2 are exclusive alternative first visits, R3 the final goal, R4 forbidden.
    Reject shared edges too: closed-zone contact would give ambiguous roles.
    """

    regions: Mapping[str, Box]

    def __post_init__(self):
        if not isinstance(self.regions, Mapping) or set(self.regions) != set(ZONE_NAMES):
            raise ValueError("Provide exactly four zones named R1, R2, R3 and R4")
        normalized = {}
        for name in ZONE_NAMES:
            box = self.regions[name]
            if not isinstance(box, Box) or box.dimension not in (2, 3):
                raise ValueError(f"{name}: expected a rectangular Box in x and y")
            if box.dimension == 3 and (box.lower[2], box.upper[2]) != (-pi, pi):
                raise ValueError(f"{name}: zones must allow every heading")
            if any(lo >= hi for lo, hi in zip(box.lower[:2], box.upper[:2])):
                raise ValueError(f"{name}: xmin < xmax and ymin < ymax are required")
            normalized[name] = Box(box.lower[:2] + (-pi,), box.upper[:2] + (pi,))
        for i, name in enumerate(ZONE_NAMES):
            for other in ZONE_NAMES[i+1:]:
                if normalized[name].intersects(normalized[other]):
                    raise ValueError(f"{name} and {other} must not overlap or touch")
        object.__setattr__(self, "regions", MappingProxyType(normalized))

    @classmethod
    def default(cls):
        return cls(paper_regions())

    @classmethod
    def from_dict(cls, data):
        if not isinstance(data, dict) or set(data) != set(ZONE_NAMES):
            raise ValueError("Provide exactly four zones named R1, R2, R3 and R4")
        boxes = {}
        for name, bounds in data.items():
            if not isinstance(bounds, dict) or set(bounds) != {"lower", "upper"}:
                raise ValueError(f"{name}: expected lower and upper coordinate arrays")
            try:
                boxes[name] = Box(bounds["lower"], bounds["upper"])
            except ValueError as exc:
                raise ValueError(f"{name}: {exc}") from exc
        return cls(boxes)

    @classmethod
    def load(cls, path):
        return cls.from_dict(json.loads(Path(path).read_text(encoding="utf-8-sig")))

    def to_dict(self):
        return {name: {"lower": list(box.lower[:2]), "upper": list(box.upper[:2])}
                for name, box in self.regions.items()}

    @property
    def fingerprint(self):
        canonical = json.dumps(self.to_dict(), sort_keys=True, separators=(",", ":"))
        return sha256(canonical.encode("utf-8")).hexdigest()[:16]

    def validate_workspace(self, config: RobotConfig):
        workspace = Box(config.state_lower, config.state_upper)
        for name, box in self.regions.items():
            if not box.is_subset_of(workspace):
                raise ValueError(f"{name}: zone must lie inside the robot workspace")

    def validate_grid(self, grid):
        self.validate_workspace(grid.robot_config)
        for name in ("R1", "R2", "R3"):
            box = self.regions[name]
            for axis in (0, 1):
                if not any(box.lower[axis] <= lo and hi <= box.upper[axis]
                           for lo, hi in zip(grid.edges[axis][:-1], grid.edges[axis][1:])):
                    raise ValueError(f"{name}: no whole grid cell fits inside this goal; "
                                     "enlarge the zone or use a finer grid (--profile paper)")

    def validate_initial_state(self, grid, state, branch="auto"):
        if branch not in ("auto", "R1", "R2"):
            raise ValueError("branch must be auto, R1 or R2")
        state = as_vector(state, 3, "initial state")
        xi = grid.q(state)
        if xi == 0:
            raise ValueError("Initial state must lie inside the robot workspace")
        cell = grid.cell_bounds(xi)
        if cell.intersects(self.regions["R4"]):
            raise ValueError("Initial state cell may intersect forbidden R4; move the start away from R4")
        if branch != "auto":
            other = "R2" if branch == "R1" else "R1"
            if cell.intersects(self.regions[other]):
                raise ValueError(f"Initial state cell may intersect excluded {other}")
        return state
