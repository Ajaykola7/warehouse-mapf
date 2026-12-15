"""Exhaustive optimal solver for tiny instances, used to check CBS.

It runs Dijkstra over the joint state of all robots, so its cost grows
exponentially with the number of robots. Use it on a handful of robots and a
few dozen cells, not on a warehouse.
"""
from __future__ import annotations

import heapq
import itertools
from typing import Optional, Sequence

from .grid import Cell, GridMap


def optimal_sum_of_costs(grid: GridMap, starts: Sequence[Cell], goals: Sequence[Cell],
                         max_states: int = 2_000_000) -> Optional[int]:
    """The smallest possible sum of costs, or None if the instance has no solution.

    A robot's cost is the time at which it settles on its goal for good. The
    search models that with a "retire" action: a robot standing on its goal
    may retire at no cost, after which it never moves again and stops adding
    to the total. Until then it adds one per time step, even while it waits on
    its goal. Raises RuntimeError past `max_states`.
    """
    starts = tuple(tuple(c) for c in starts)
    goals = tuple(tuple(c) for c in goals)
    n = len(starts)
    everyone = (1 << n) - 1

    best = {(starts, 0): 0}
    heap = [(0, starts, 0)]
    while heap:
        cost, positions, retired = heapq.heappop(heap)
        if best.get((positions, retired), -1) != cost:
            continue
        if retired == everyone:
            return cost
        if len(best) > max_states:
            raise RuntimeError("instance too large for the exhaustive solver")

        # Retire any one robot that is standing on its goal.
        for i in range(n):
            if not retired >> i & 1 and positions[i] == goals[i]:
                key = (positions, retired | 1 << i)
                if cost < best.get(key, cost + 1):
                    best[key] = cost
                    heapq.heappush(heap, (cost, positions, retired | 1 << i))

        # One time step: every active robot waits or moves to a neighbour.
        active = [i for i in range(n) if not retired >> i & 1]
        options = [
            ((positions[i],) + grid.neighbors(positions[i])) if i in active else (positions[i],)
            for i in range(n)
        ]
        step_cost = cost + len(active)
        for nxt in itertools.product(*options):
            if len(set(nxt)) != n:
                continue                                    # two robots in one cell
            swap = False
            for i in range(n):
                for j in range(i + 1, n):
                    if nxt[i] == positions[j] and nxt[j] == positions[i] and nxt[i] != positions[i]:
                        swap = True
            if swap:
                continue
            key = (nxt, retired)
            if step_cost < best.get(key, step_cost + 1):
                best[key] = step_cost
                heapq.heappush(heap, (step_cost, nxt, retired))
    return None
