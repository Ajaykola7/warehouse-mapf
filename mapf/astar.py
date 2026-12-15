"""Space-time A*: the shortest path for one robot through a grid where some
(cell, time) pairs and some moves are forbidden.

A path is a list of cells; path[t] is where the robot is at time t. Each step
is a move to a neighbouring cell or a wait. The robot stays on its goal
forever after the path ends, so the path may only end once nothing forbids
the goal cell at any later time.
"""
from __future__ import annotations

import heapq
from typing import AbstractSet, Dict, List, Mapping, Optional, Tuple

from .grid import Cell, GridMap

VertexConstraint = Tuple[Cell, int]             # may not be in `cell` at time t
EdgeConstraint = Tuple[Cell, Cell, int]         # may not move from -> to arriving at time t

_NEVER = float("inf")


def space_time_astar(
    grid: GridMap,
    start: Cell,
    goal: Cell,
    vertex: AbstractSet[VertexConstraint] = frozenset(),
    edge: AbstractSet[EdgeConstraint] = frozenset(),
    parked: Optional[Mapping[Cell, int]] = None,
    max_time: Optional[int] = None,
    distances: Optional[Mapping[Cell, int]] = None,
) -> Optional[List[Cell]]:
    """Shortest constrained path from start to goal, or None.

    `parked` maps a cell to the time from which it is blocked for good (another
    robot resting on its goal). `distances` is grid.distances_to(goal), passed
    in when the caller already has it. `max_time` caps the search; by default
    it is late enough that a path is found whenever one exists.
    """
    parked = parked or {}
    if distances is None:
        distances = grid.distances_to(goal)
    if start not in distances:
        return None                                     # the goal cannot be reached at all
    if goal in parked:
        return None                                     # someone else rests there for good
    if (start, 0) in vertex or parked.get(start, _NEVER) <= 0:
        return None

    # Last moment the goal is forbidden: the path must end after it.
    earliest_finish = 1 + max((t for cell, t in vertex if cell == goal), default=-1)
    if max_time is None:
        latest_change = max(
            [t for _, t in vertex] + [t for _, _, t in edge] + list(parked.values()) + [0])
        # After the last change the world is static; any reachable goal is then
        # at most one step per cell away.
        max_time = latest_change + len(distances) + 1

    # g equals the time, so each (cell, time) state is generated at most once.
    start_state = (start, 0)
    parent: Dict[Tuple[Cell, int], Optional[Tuple[Cell, int]]] = {start_state: None}
    open_heap = [(distances[start], distances[start], 0, start)]
    while open_heap:
        _, _, t, cell = heapq.heappop(open_heap)
        if cell == goal and t >= earliest_finish:
            path = []
            state: Optional[Tuple[Cell, int]] = (cell, t)
            while state is not None:
                path.append(state[0])
                state = parent[state]
            path.reverse()
            return path
        if t >= max_time:
            continue
        nt = t + 1
        for nxt in (cell,) + grid.neighbors(cell):
            if (nxt, nt) in parent:
                continue
            if (nxt, nt) in vertex or (cell, nxt, nt) in edge:
                continue
            if parked.get(nxt, _NEVER) <= nt:
                continue
            parent[(nxt, nt)] = (cell, t)
            h = distances[nxt]
            # Lowest f first; on ties the state closer to the goal.
            heapq.heappush(open_heap, (nt + h, h, nt, nxt))
    return None
