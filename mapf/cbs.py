"""Conflict-Based Search (Sharon et al., 2015): optimal multi-robot path finding.

Plan every robot on its own, find the first place two of them collide, and
branch: in one branch the first robot is forbidden from that cell at that
time, in the other the second robot is. Nodes are explored cheapest first, so
the first conflict-free node is optimal for the sum of path costs.
"""
from __future__ import annotations

import heapq
import itertools
from dataclasses import dataclass
from typing import Dict, FrozenSet, List, Optional, Sequence, Tuple

from .astar import EdgeConstraint, VertexConstraint, space_time_astar
from .grid import Cell, GridMap

Path = List[Cell]
# ("vertex", i, j, cell, t): robots i and j are both in `cell` at time t.
# ("edge", i, j, a, b, t): robot i moves a -> b while robot j moves b -> a, arriving at time t.
Conflict = Tuple


@dataclass
class Solution:
    paths: List[Path]
    cost: int               # sum over robots of the time each one settles on its goal
    nodes_expanded: int     # high-level search nodes (0 for prioritized planning)


def path_cost(path: Path) -> int:
    return len(path) - 1


def sum_of_costs(paths: Sequence[Path]) -> int:
    return sum(path_cost(p) for p in paths)


def position_at(path: Path, t: int) -> Cell:
    """A robot stays on its last cell after its path ends."""
    return path[t] if t < len(path) else path[-1]


def find_conflicts(paths: Sequence[Path]) -> List[Conflict]:
    """Every collision between the paths, earliest first."""
    conflicts: List[Conflict] = []
    horizon = max(len(p) for p in paths)
    for t in range(horizon):
        occupied: Dict[Cell, int] = {}
        for agent, path in enumerate(paths):
            cell = position_at(path, t)
            if cell in occupied:
                conflicts.append(("vertex", occupied[cell], agent, cell, t))
            else:
                occupied[cell] = agent
        if t == 0:
            continue
        moves: Dict[Tuple[Cell, Cell], int] = {}
        for agent, path in enumerate(paths):
            a, b = position_at(path, t - 1), position_at(path, t)
            if a == b:
                continue
            if (b, a) in moves:
                other = moves[(b, a)]
                conflicts.append(("edge", other, agent, b, a, t))
            moves[(a, b)] = agent
    return conflicts


def check_instance(grid: GridMap, starts: Sequence[Cell], goals: Sequence[Cell]) -> None:
    if len(starts) != len(goals):
        raise ValueError("starts and goals must have the same length")
    if len(starts) == 0:
        raise ValueError("need at least one robot")
    starts = [tuple(c) for c in starts]
    goals = [tuple(c) for c in goals]
    for name, cells in (("start", starts), ("goal", goals)):
        for cell in cells:
            if not grid.free(cell):
                raise ValueError("%s %r is not a free cell" % (name, cell))
        if len(set(cells)) != len(cells):
            raise ValueError("two robots share a %s cell" % name)


def cbs(grid: GridMap, starts: Sequence[Cell], goals: Sequence[Cell], max_nodes: int = 10000) -> Optional[Solution]:
    """Optimal collision-free paths, or None.

    None means either that some robot cannot reach its goal at all, or that
    the search hit `max_nodes` before finding a solution.
    """
    check_instance(grid, starts, goals)
    starts = [tuple(c) for c in starts]
    goals = [tuple(c) for c in goals]
    n = len(starts)
    distances = [grid.distances_to(goal) for goal in goals]

    paths: List[Path] = []
    for i in range(n):
        path = space_time_astar(grid, starts[i], goals[i], distances=distances[i])
        if path is None:
            return None
        paths.append(path)

    empty: Tuple[FrozenSet[VertexConstraint], FrozenSet[EdgeConstraint]] = (frozenset(), frozenset())
    counter = itertools.count()
    conflicts = find_conflicts(paths)
    # Cheapest first; among equals, the node with fewer collisions left.
    open_heap = [(sum_of_costs(paths), len(conflicts), next(counter), [empty] * n, paths, conflicts)]
    expanded = 0
    while open_heap:
        cost, _, _, constraints, paths, conflicts = heapq.heappop(open_heap)
        if not conflicts:
            return Solution(paths, cost, expanded)
        if expanded >= max_nodes:
            return None
        expanded += 1

        conflict = conflicts[0]
        if conflict[0] == "vertex":
            _, i, j, cell, t = conflict
            branches = [(i, (cell, t), None), (j, (cell, t), None)]
        else:
            _, i, j, a, b, t = conflict
            branches = [(i, None, (a, b, t)), (j, None, (b, a, t))]

        for agent, new_vertex, new_edge in branches:
            vertex, edge = constraints[agent]
            if new_vertex is not None:
                vertex = vertex | {new_vertex}
            if new_edge is not None:
                edge = edge | {new_edge}
            path = space_time_astar(grid, starts[agent], goals[agent], vertex, edge, distances=distances[agent])
            if path is None:
                continue
            child_constraints = list(constraints)
            child_constraints[agent] = (vertex, edge)
            child_paths = list(paths)
            child_paths[agent] = path
            child_conflicts = find_conflicts(child_paths)
            heapq.heappush(open_heap, (
                sum_of_costs(child_paths), len(child_conflicts), next(counter),
                child_constraints, child_paths, child_conflicts))
    return None
