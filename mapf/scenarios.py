"""Seeded random problem instances."""
from __future__ import annotations

import random
from typing import List, Tuple

from .grid import Cell, GridMap


def random_instance(grid: GridMap, robots: int, seed: int) -> Tuple[List[Cell], List[Cell]]:
    """Distinct random starts and distinct random goals, all in one connected
    region so that every robot can reach its goal when it is alone."""
    rng = random.Random(seed)
    cells = grid.free_cells()
    if not cells:
        raise ValueError("the map has no free cells")
    # Use the largest connected region.
    remaining = set(cells)
    region: List[Cell] = []
    while remaining:
        component = sorted(grid.distances_to(min(remaining)))
        remaining -= set(component)
        if len(component) > len(region):
            region = component
    if robots < 1 or robots > len(region):
        raise ValueError("cannot place %d robots on %d connected cells" % (robots, len(region)))
    starts = rng.sample(region, robots)
    goals = rng.sample(region, robots)
    return starts, goals
