"""Shared paper region geometry; mission labeling decisions belong to Group 3."""

from math import pi

from .geometry import Box


def paper_regions() -> dict[str, Box]:
    return {
        "R1": Box((4.0, 8.5, -pi), (5.0, 9.5, pi)),
        "R2": Box((8.5, 2.0, -pi), (9.5, 3.0, pi)),
        "R3": Box((2.0, 0.5, -pi), (3.0, 1.5, pi)),
        "R4": Box((3.0, 3.0, -pi), (7.0, 7.0, pi)),
    }


def region_relations(cell: Box) -> dict[str, frozenset[str]]:
    """Return certain/possible region membership, not a single guessed label.

    Closed-cell intersection is deliberately conservative at region boundaries.
    A partially intersecting cell must not be labeled by its center alone.
    """
    if cell.dimension != 3:
        raise ValueError("A robot region query needs a three-dimensional box")
    regions = paper_regions()
    return {
        "contained_in": frozenset(name for name, region in regions.items()
                                  if cell.is_subset_of(region)),
        "intersects": frozenset(name for name, region in regions.items()
                                if cell.intersects(region)),
    }
