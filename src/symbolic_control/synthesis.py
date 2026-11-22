"""Robust finite-mission reachability using the existing enclosure contract.

NumPy summed-volume queries evaluate the universal successor condition without
materializing millions of Python transition sets. Box endpoints are obtained
from the existing scalar enclosure implementation, not a different dynamics.
"""

from dataclasses import asdict
import json
from pathlib import Path

import numpy as np

from .discretization import ControlGrid, UniformStateGrid
from .overapproximation import reachable_box_unwrapped
from .zones import RobotZones
from .robot_model import RealModel


class BoxTransitions:
    """Exact Cartesian successor ranges for the existing uniform-grid boxes."""

    def __init__(self, model, grid, controls):
        if model.config != grid.robot_config or model.config != controls.robot_config:
            raise ValueError("Mismatched model configurations")
        if grid.grid_config != controls.grid_config:
            raise ValueError("Mismatched grids")
        self.grid, self.controls = grid, controls
        self.shape = grid.counts
        nx, ny, nt = self.shape
        nv, no = controls.grid_config.control_counts
        self.ranges = []
        # Position updates/radii are separable in x and y for this model.
        for iv in range(nv):
            axes = []
            for axis, count in enumerate((nx, ny)):
                lower, upper = np.zeros((count, nt), dtype=int), np.zeros((count, nt), dtype=int)
                valid = np.zeros((count, nt), dtype=bool)
                for i in range(count):
                    for k in range(nt):
                        indices = (i, 0, k) if axis == 0 else (0, i, k)
                        cell = grid.cell_bounds(grid.indices_to_id(indices))
                        box = reachable_box_unwrapped(cell, controls.p(iv*no), model, method="control")
                        overlap = grid._overlap_indices(grid.edges[axis], box.lower[axis], box.upper[axis])
                        lower[i, k], upper[i, k] = overlap.start, overlap.stop
                        valid[i, k] = (box.lower[axis] >= model.config.state_lower[axis]
                                       and box.upper[axis] <= model.config.state_upper[axis])
                axes.append((lower, upper, valid))
            self.ranges.append(axes)
        self.angles = []
        from .geometry import split_angle_box
        for io in range(no):
            lower, upper = np.zeros(nt, dtype=int), np.zeros(nt, dtype=int)
            for k in range(nt):
                cell = grid.cell_bounds(grid.indices_to_id((0, 0, k)))
                box = reachable_box_unwrapped(cell, controls.p(io), model, method="control")
                indices = set()
                for part in split_angle_box(box):
                    indices.update(grid._overlap_indices(grid.edges[2], part.lower[2], part.upper[2]))
                    if part.lower[2] == grid.edges[2][0]:
                        indices.add(nt-1)
                    if part.upper[2] == grid.edges[2][-1]:
                        indices.add(0)
                ordered = sorted(indices)
                if ordered[-1]-ordered[0]+1 == len(ordered):
                    lower[k], upper[k] = ordered[0], ordered[-1]+1
                else:
                    gaps = [i for i in range(len(ordered)-1) if ordered[i+1]-ordered[i]>1]
                    if len(gaps) != 1:
                        raise ValueError("Angular successor set is not a circular interval")
                    pivot = gaps[0]
                    lower[k], upper[k] = ordered[pivot+1], ordered[pivot]+nt+1
            self.angles.append((lower, upper))

    def integral(self, mask):
        tiled = np.tile(np.asarray(mask, dtype=np.int32).reshape(self.shape), (1, 1, 2))
        result = np.pad(tiled, ((1, 0), (1, 0), (1, 0)))
        for axis in range(3):
            result = result.cumsum(axis=axis, dtype=np.int32)
        return result

    def action_predecessor(self, integral, sigma):
        """True exactly when the nonempty g(xi,sigma) is wholly in mask."""
        no = self.controls.grid_config.control_counts[1]
        iv, io = divmod(sigma, no)
        (xl, xh, xv), (yl, yh, yv) = self.ranges[iv]
        tl, th = self.angles[io]
        a, b = xl[:, None, :], xh[:, None, :]
        c, d = yl[None, :, :], yh[None, :, :]
        e, f = tl[None, None, :], th[None, None, :]
        total = (integral[b, d, f]-integral[a, d, f]-integral[b, c, f]-integral[b, d, e]
                 +integral[a, c, f]+integral[a, d, e]+integral[b, c, e]-integral[a, c, e])
        volume = (b-a)*(d-c)*(f-e)
        return xv[:, None, :] & yv[None, :, :] & (volume>0) & (total==volume)


def reachability(transitions, safe, target, *, progress=None, max_iterations=500, successor_mask=None):
    """Least fixed point; store an action whose every successor has lower rank."""
    shape = transitions.shape
    safe, target = np.broadcast_to(safe, shape), np.broadcast_to(target, shape)
    solved = (safe & target).copy()
    rank = np.full(shape, -1, dtype=np.int32)
    rank[solved] = 0
    policy = np.full(shape, -1, dtype=np.int16)
    # An empty target has an empty least fixed point. Avoid all action queries.
    if successor_mask is None and not solved.any():
        return rank, policy
    nv, no = transitions.controls.grid_config.control_counts
    # Prefer larger linear speeds, then angular speeds closest to zero.
    angular_order = sorted(range(no), key=lambda io: abs(transitions.controls.p(io)[1]))
    actions = [iv*no+io for iv in reversed(range(nv)) for io in angular_order]
    for iteration in range(1, max_iterations+1):
        table = transitions.integral(successor_mask(solved) if successor_mask else solved)
        added = np.zeros(shape, dtype=bool)
        for sigma in actions:
            incoming = transitions.action_predecessor(table, sigma) & safe & ~solved & ~added
            policy[incoming] = sigma
            added |= incoming
        count = int(added.sum())
        if progress:
            progress(iteration, count, int(solved.sum())+count)
        if count == 0:
            return rank, policy
        rank[added] = iteration
        solved |= added
    raise RuntimeError("Reachability iteration limit reached before the fixed point")


def region_masks(grid, zones=None):
    """Whole-cell goals and possible forbidden-region intersections."""
    contained, intersects = {}, {}
    xl, xh = np.array(grid.edges[0][:-1])[:, None, None], np.array(grid.edges[0][1:])[:, None, None]
    yl, yh = np.array(grid.edges[1][:-1])[None, :, None], np.array(grid.edges[1][1:])[None, :, None]
    zones = RobotZones.default() if zones is None else zones
    zones.validate_workspace(grid.robot_config)
    for name, box in zones.regions.items():
        contained[name] = (xl>=box.lower[0]) & (xh<=box.upper[0]) & (yl>=box.lower[1]) & (yh<=box.upper[1])
        intersects[name] = (xl<=box.upper[0]) & (xh>=box.lower[0]) & (yl<=box.upper[1]) & (yh>=box.lower[1])
    return contained, intersects


class MissionPolicy:
    """Phases: 0 before R1, 1 after R1, 2 after R2, 3 before R2, 4 done.

    Choose a branch at initialization, then preserve that choice. A whole-cell
    observation acknowledges the first visit; uncertain boundary cells can be
    traversed because the other first region is excluded throughout that branch.
    """

    complete_phase = 4

    def __init__(self, model, grid, controls, ranks, actions, branch="auto", *, zones=None):
        self.model, self.grid, self.controls = model, grid, controls
        self.ranks, self.actions, self.branch = ranks, actions, branch
        self.zones = RobotZones.default() if zones is None else zones
        self.contained, self.intersects = region_masks(grid, self.zones)

    def initial_phase(self, xi):
        indices = self.grid.id_to_indices(xi)
        choices = [phase for name, phase in (("R1", 0), ("R2", 3))
                   if self.branch in ("auto", name) and self.ranks[phase][indices] >= 0]
        if not choices:
            raise ValueError("Initial state is outside both branch winning sets")
        return min(choices, key=lambda phase: self.ranks[phase][indices])

    def observe(self, xi, phase, state=None):
        if xi == 0:
            raise ValueError("Robot exited the workspace")
        ix, iy, _ = self.grid.id_to_indices(xi)
        if self.intersects["R4"][ix, iy, 0]:
            raise ValueError("Robot cell may intersect forbidden R4")
        other = "R2" if phase in (0, 1) else "R1"
        if phase != 4 and self.intersects[other][ix, iy, 0]:
            raise ValueError(f"Robot cell may intersect the excluded region {other}")
        if phase in (1, 2):
            if self.contained["R3"][ix, iy, 0]:
                return 4
        if phase in (0, 3):
            name, next_phase = ("R1", 1) if phase == 0 else ("R2", 2)
            if self.contained[name][ix, iy, 0]:
                return next_phase
        return phase

    def action(self, xi, phase):
        indices = self.grid.id_to_indices(xi)
        sigma = int(self.actions[phase][indices])
        if sigma < 0:
            raise ValueError(f"No winning action for xi={xi}, phase={phase}")
        return sigma

    def metadata(self):
        return {"schema":"mission-policy-4", "enclosure":"control", "robot_config":asdict(self.model.config),
                "grid_config":asdict(self.grid.grid_config), "branch":self.branch,
                "zones":self.zones.to_dict(),
                "mission":"exclusive R1 or R2, then R3; avoid R4",
                "labeling":"whole-cell goals; intersecting forbidden cells excluded; branch fixed at initialization",
                "phases":["before R1", "after R1", "after R2", "before R2", "complete"]}

    def save(self, path):
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(path, metadata=json.dumps(self.metadata()),
                            ranks=np.stack(self.ranks), actions=np.stack(self.actions))


class FeedbackMissionPolicy(MissionPolicy):
    """One uncommitted initial mode; the observed first visit changes memory.

    0: neither visited; 1: R1 visited; 2: R2 visited; 4: complete.
    No first region is selected at startup.
    """

    complete_phase = 4

    def initial_phase(self, xi):
        if self.ranks[0][self.grid.id_to_indices(xi)] < 0:
            raise ValueError("Initial state is outside the mission winning set")
        return 0

    def observe(self, xi, phase, state=None):
        if xi == 0:
            raise ValueError("Robot exited the workspace")
        ix, iy, _ = self.grid.id_to_indices(xi)
        if self.intersects["R4"][ix, iy, 0]:
            raise ValueError("Robot cell may intersect forbidden R4")
        # With a measured state, latch the actual first-region visit, including
        # boundary cells. Synthesis accounts for every possible label there.
        if state is None:
            visited = {name for name in ("R1", "R2") if self.contained[name][ix, iy, 0]}
        else:
            visited = {name for name, box in self.zones.regions.items()
                       if name in ("R1", "R2") and box.contains(state)}
        if phase == 0:
            if "R1" in visited:
                return 1
            if "R2" in visited:
                return 2
        if phase in (1, 2):
            other = "R2" if phase == 1 else "R1"
            if self.intersects[other][ix, iy, 0]:
                raise ValueError(f"Robot cell may intersect excluded {other} after the first visit")
            if self.contained["R3"][ix, iy, 0]:
                return self.complete_phase
        return phase

    def first_stage_successors(self, unvisited_winning):
        """Require every possible observation of a successor cell to be winning."""
        first1, first2 = self.intersects["R1"], self.intersects["R2"]
        certain = self.contained["R1"] | self.contained["R2"]
        return (~self.intersects["R4"]
                & (~first1 | (self.ranks[1]>=0))
                & (~first2 | (self.ranks[2]>=0))
                & (certain | unvisited_winning))

    def successor_ranks(self, xi, phase):
        """Ranks of successors that can retain this mode; validate new modes."""
        indices = self.grid.id_to_indices(xi)
        if phase != 0:
            return [int(self.ranks[phase][indices])]
        ix, iy, _ = indices
        for name, next_phase in (("R1", 1), ("R2", 2)):
            if self.intersects[name][ix, iy, 0] and self.ranks[next_phase][indices] < 0:
                raise RuntimeError("Action permits a first visit outside the continuation winning set")
        certain = self.contained["R1"][ix, iy, 0] or self.contained["R2"][ix, iy, 0]
        return [] if certain else [int(self.ranks[0][indices])]

    def metadata(self):
        result = super().metadata()
        result.update({"schema":"feedback-mission-policy-2", "branch":"uncommitted",
                       "mission":"exclusive R1 or R2, then R3; avoid R4",
                       "mode":"exclusive",
                       "labeling":"actual first-region observation; all possible boundary labels checked in synthesis",
                       "phases":{"0":"neither visited", "1":"R1 visited", "2":"R2 visited", "4":"complete"}})
        return result


def synthesize_feedback_mission(model, grid, controls, transitions, progress, zones=None):
    contained, intersects = region_masks(grid, zones)
    ranks, actions = [None]*3, [None]*3
    for visited, phase, other in (("R1", 1, "R2"), ("R2", 2, "R1")):
        safe = ~intersects["R4"] & ~intersects[other]
        target = contained["R3"]
        callback = (lambda i, n, total, label=f"after observed {visited}": progress(label, i, n, total)) if progress else None
        ranks[phase], actions[phase] = reachability(transitions, safe, target, progress=callback)
    target = (contained["R1"] & (ranks[1]>=0)) | (contained["R2"] & (ranks[2]>=0))
    policy = FeedbackMissionPolicy(model, grid, controls, ranks, actions, zones=zones)
    # Continuation winning sets stay fixed during this solve. Build these masks
    # once, instead of allocating/rechecking both rank arrays on every layer.
    continuation_safe = policy.first_stage_successors(np.ones(transitions.shape, dtype=bool))
    certain = contained["R1"] | contained["R2"]
    callback = (lambda i, n, total: progress("neither visited: either first region", i, n, total)) if progress else None
    ranks[0], actions[0] = reachability(transitions, ~intersects["R4"], target, progress=callback,
                                       successor_mask=lambda solved: continuation_safe & (certain | solved))
    return policy


def synthesize_mission(model, grid, controls, *, branch="auto", progress=None, zones=None):
    if branch not in ("auto", "R1", "R2"):
        raise ValueError("branch must be auto, R1 or R2")
    zones = RobotZones.default() if zones is None else zones
    zones.validate_grid(grid)
    transitions = BoxTransitions(model, grid, controls)
    if branch == "auto":
        return synthesize_feedback_mission(model, grid, controls, transitions, progress, zones)
    contained, intersects = region_masks(grid, zones)
    # A forced branch only needs its before/after solves. Keep the phase layout
    # stable for logs and mark the two unused phases as losing.
    ranks = [np.full(grid.counts, -1, dtype=np.int32) for _ in range(4)]
    policies = [np.full(grid.counts, -1, dtype=np.int16) for _ in range(4)]
    for name, phase in (("R1", 1), ("R2", 2)):
        if name != branch:
            continue
        other = "R2" if name == "R1" else "R1"
        safe = ~intersects["R4"] & ~intersects[other]
        callback = (lambda i, n, total, label=f"after {name}": progress(label, i, n, total)) if progress else None
        ranks[phase], policies[phase] = reachability(transitions, safe, contained["R3"], progress=callback)
    for name, before, after in (("R1", 0, 1), ("R2", 3, 2)):
        if name != branch:
            continue
        other = "R2" if name == "R1" else "R1"
        targets = contained[name] & (ranks[after]>=0)
        safe = ~intersects["R4"] & ~intersects[other]
        callback = (lambda i, n, total, label=f"before {name}": progress(label, i, n, total)) if progress else None
        ranks[before], policies[before] = reachability(transitions, safe, targets, progress=callback)
    return MissionPolicy(model, grid, controls, ranks, policies, branch, zones=zones)


def load_policy(path, model, grid, controls, branch="auto", *, zones=None):
    with np.load(path, allow_pickle=False) as saved:
        if branch == "auto":
            policy = FeedbackMissionPolicy(model, grid, controls, list(saved["ranks"]), list(saved["actions"]), zones=zones)
        else:
            policy = MissionPolicy(model, grid, controls, list(saved["ranks"]), list(saved["actions"]), branch, zones=zones)
        if json.loads(str(saved["metadata"])) != json.loads(json.dumps(policy.metadata())):
            raise ValueError("Cached policy does not match the requested configuration")
        if any(array.shape != grid.counts for array in policy.ranks+policy.actions):
            raise ValueError("Cached policy has invalid dimensions")
        expected_count = 3 if branch == "auto" else 4
        if len(policy.ranks) != expected_count or len(policy.actions) != expected_count:
            raise ValueError("Cached policy has the wrong number of mission phases")
    return policy
