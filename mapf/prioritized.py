"""Prioritized planning: the fast baseline.

Robots plan one after another. Each treats the paths already planned as
moving obstacles. It is quick, but it is neither complete nor optimal: an
early robot never makes room for a later one.
"""
from __future__ import annotations

from typing import Dict, List, Optional, Sequence, Set

from .astar import EdgeConstraint, VertexConstraint, space_time_astar
from .cbs import Path, Solution, check_instance, sum_of_costs
from .grid import Cell, GridMap


def prioritized(
    grid: GridMap,
    starts: Sequence[Cell],
    goals: Sequence[Cell],
    order: Optional[Sequence[int]] = None,
) -> Optional[Solution]:
    """Plan robots in `order` (default 0, 1, 2, ...). None if some robot gets stuck."""
    check_instance(grid, starts, goals)
    starts = [tuple(c) for c in starts]
    goals = [tuple(c) for c in goals]
    n = len(starts)
    order = list(range(n)) if order is None else list(order)
    if sorted(order) != list(range(n)):
        raise ValueError("order must be a permutation of the robot indices")

    vertex: Set[VertexConstraint] = set()
    edge: Set[EdgeConstraint] = set()
    parked: Dict[Cell, int] = {}
    paths: List[Optional[Path]] = [None] * n
    for agent in order:
        path = space_time_astar(grid, starts[agent], goals[agent], vertex, edge, parked)
        if path is None:
            return None
        paths[agent] = path
        for t, cell in enumerate(path):
            vertex.add((cell, t))
            if t > 0 and path[t - 1] != cell:
                edge.add((cell, path[t - 1], t))        # nobody may swap places with this robot
        parked[path[-1]] = len(path) - 1                # it rests on its goal from here on
    return Solution(paths, sum_of_costs(paths), 0)
