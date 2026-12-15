"""A 4-connected grid map. Cells are (x, y); row 0 is the top row of the text map."""
from __future__ import annotations

from collections import deque
from typing import Dict, List, Mapping, Optional, Sequence, Tuple

Cell = Tuple[int, int]

_STEPS = ((1, 0), (-1, 0), (0, 1), (0, -1))


class GridMap:
    def __init__(self, rows: Sequence[str]):
        rows = list(rows)
        if not rows or not rows[0]:
            raise ValueError("empty map")
        if any(len(row) != len(rows[0]) for row in rows):
            raise ValueError("map rows must all have the same length")
        self.width = len(rows[0])
        self.height = len(rows)
        self._blocked = frozenset(
            (x, y) for y, row in enumerate(rows) for x, ch in enumerate(row) if ch == "#")
        self._neighbors: Dict[Cell, Tuple[Cell, ...]] = {}
        for y in range(self.height):
            for x in range(self.width):
                if (x, y) in self._blocked:
                    continue
                self._neighbors[(x, y)] = tuple(
                    (x + dx, y + dy) for dx, dy in _STEPS if self.free((x + dx, y + dy)))

    @classmethod
    def from_text(cls, text: str) -> "GridMap":
        return cls([line for line in text.splitlines() if line.strip()])

    def in_bounds(self, cell: Cell) -> bool:
        return 0 <= cell[0] < self.width and 0 <= cell[1] < self.height

    def free(self, cell: Cell) -> bool:
        return self.in_bounds(cell) and cell not in self._blocked

    def neighbors(self, cell: Cell) -> Tuple[Cell, ...]:
        """Free cells one step away (not including the cell itself)."""
        return self._neighbors[cell]

    def free_cells(self) -> List[Cell]:
        return sorted(self._neighbors)

    def distances_to(self, goal: Cell) -> Dict[Cell, int]:
        """Shortest step count from every cell that can reach `goal`."""
        if not self.free(goal):
            return {}
        dist = {goal: 0}
        queue = deque([goal])
        while queue:
            cell = queue.popleft()
            for nxt in self._neighbors[cell]:
                if nxt not in dist:
                    dist[nxt] = dist[cell] + 1
                    queue.append(nxt)
        return dist

    def render(self, marks: Optional[Mapping[Cell, str]] = None) -> str:
        """Text picture: '#' shelf, '.' floor, plus one character per marked cell."""
        marks = marks or {}
        lines = []
        for y in range(self.height):
            lines.append("".join(
                marks.get((x, y), "#" if (x, y) in self._blocked else ".") for x in range(self.width)))
        return "\n".join(lines)


def warehouse_map(shelf_rows: int = 3, shelf_cols: int = 6, shelf_width: int = 2, shelf_height: int = 2) -> GridMap:
    """Blocks of shelving separated by one-cell aisles, with an open lane all round."""
    if min(shelf_rows, shelf_cols, shelf_width, shelf_height) < 1:
        raise ValueError("all sizes must be at least 1")
    width = 1 + shelf_cols * (shelf_width + 1)
    height = 1 + shelf_rows * (shelf_height + 1)
    rows = []
    for y in range(height):
        row = ""
        for x in range(width):
            in_shelf_x = x % (shelf_width + 1) != 0
            in_shelf_y = y % (shelf_height + 1) != 0
            row += "#" if in_shelf_x and in_shelf_y else "."
        rows.append(row)
    return GridMap(rows)
