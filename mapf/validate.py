"""An independent check of a multi-robot plan.

This shares no code with the planners, so it can catch their mistakes.
"""
from __future__ import annotations

from typing import List, Sequence

from .grid import Cell, GridMap


def validate(grid: GridMap, starts: Sequence[Cell], goals: Sequence[Cell], paths: Sequence[Sequence[Cell]]) -> List[str]:
    """Return every problem found in the plan. An empty list means it is valid."""
    problems: List[str] = []
    if not (len(starts) == len(goals) == len(paths)):
        return ["expected one path per robot"]

    for i, path in enumerate(paths):
        if len(path) == 0:
            problems.append("robot %d has an empty path" % i)
            continue
        if tuple(path[0]) != tuple(starts[i]):
            problems.append("robot %d does not begin on its start" % i)
        if tuple(path[-1]) != tuple(goals[i]):
            problems.append("robot %d does not end on its goal" % i)
        for t, cell in enumerate(path):
            if not grid.free(tuple(cell)):
                problems.append("robot %d is on a blocked cell at t=%d" % (i, t))
            if t > 0:
                dx = abs(cell[0] - path[t - 1][0])
                dy = abs(cell[1] - path[t - 1][1])
                if dx + dy > 1:
                    problems.append("robot %d jumps at t=%d" % (i, t))
    if problems:
        return problems

    def where(i: int, t: int) -> Cell:
        path = paths[i]
        return tuple(path[min(t, len(path) - 1)])

    horizon = max(len(p) for p in paths)
    n = len(paths)
    for t in range(horizon):
        for i in range(n):
            for j in range(i + 1, n):
                if where(i, t) == where(j, t):
                    problems.append("robots %d and %d collide in %r at t=%d" % (i, j, where(i, t), t))
                if t > 0 and where(i, t) == where(j, t - 1) and where(j, t) == where(i, t - 1) \
                        and where(i, t) != where(i, t - 1):
                    problems.append("robots %d and %d swap places at t=%d" % (i, j, t))
    return problems
