import random
import unittest

from mapf import GridMap, space_time_astar, warehouse_map


def time_expanded_cost(grid, start, goal, vertex, edge, parked, horizon):
    """Earliest valid finish time by flooding the reachable set one step at a
    time. Written separately from space_time_astar so each can check the other."""
    if goal in parked or (start, 0) in vertex or parked.get(start, 10 ** 9) <= 0:
        return None
    last_block = max([t for cell, t in vertex if cell == goal] + [-1])
    reach = {start}
    for t in range(horizon + 1):
        if goal in reach and t > last_block:
            return t
        nxt = set()
        for cell in reach:
            for n in (cell,) + grid.neighbors(cell):
                if (n, t + 1) in vertex or (cell, n, t + 1) in edge:
                    continue
                if n in parked and parked[n] <= t + 1:
                    continue
                nxt.add(n)
        reach = nxt
        if not reach:
            return None
    return None


def assert_path_obeys(test, grid, path, start, goal, vertex, edge, parked):
    test.assertEqual(path[0], start)
    test.assertEqual(path[-1], goal)
    for t, cell in enumerate(path):
        test.assertTrue(grid.free(cell))
        test.assertNotIn((cell, t), vertex)
        test.assertFalse(cell in parked and parked[cell] <= t)
        if t > 0:
            prev = path[t - 1]
            test.assertLessEqual(abs(cell[0] - prev[0]) + abs(cell[1] - prev[1]), 1)
            test.assertNotIn((prev, cell, t), edge)
    # Nothing forbids the goal after the robot has settled there.
    for cell, t in vertex:
        if cell == goal:
            test.assertLess(t, len(path) - 1)


class Grid(unittest.TestCase):
    def test_parsing_and_neighbors(self):
        grid = GridMap(["..#", "...", "#.."])
        self.assertEqual((grid.width, grid.height), (3, 3))
        self.assertFalse(grid.free((2, 0)))
        self.assertFalse(grid.free((-1, 0)))
        self.assertFalse(grid.free((0, 3)))
        self.assertEqual(set(grid.neighbors((1, 1))), {(0, 1), (2, 1), (1, 0), (1, 2)})
        self.assertEqual(set(grid.neighbors((0, 0))), {(1, 0), (0, 1)})
        self.assertEqual(len(grid.free_cells()), 7)

    def test_from_text_and_render(self):
        grid = GridMap.from_text("""
            ..#
            ...
        """.replace(" ", ""))
        self.assertEqual(grid.render(), "..#\n...")
        self.assertEqual(grid.render({(0, 0): "A", (2, 1): "b"}), "A.#\n..b")

    def test_rejects_bad_maps(self):
        for rows in ([], [""], ["..", "..."]):
            with self.assertRaises(ValueError):
                GridMap(rows)

    def test_distances(self):
        grid = GridMap([".....", ".###.", "....."])
        dist = grid.distances_to((2, 0))
        self.assertEqual(dist[(2, 0)], 0)
        self.assertEqual(dist[(2, 2)], 6)           # round either end of the wall
        self.assertEqual(len(dist), 12)
        walled = GridMap([".#.", ".#.", ".#."])
        self.assertNotIn((2, 0), walled.distances_to((0, 0)))
        self.assertEqual(walled.distances_to((1, 0)), {})

    def test_warehouse_map(self):
        grid = warehouse_map(shelf_rows=3, shelf_cols=6)
        self.assertEqual((grid.width, grid.height), (19, 10))
        self.assertEqual(grid.width * grid.height - len(grid.free_cells()), 3 * 6 * 4)   # 18 shelves of 2x2
        # Every free cell reaches every other one.
        self.assertEqual(len(grid.distances_to((0, 0))), len(grid.free_cells()))
        with self.assertRaises(ValueError):
            warehouse_map(shelf_rows=0)


class SpaceTimeAStar(unittest.TestCase):
    def setUp(self):
        self.grid = GridMap([".....", ".###.", "....."])

    def test_no_constraints_is_the_shortest_path(self):
        path = space_time_astar(self.grid, (0, 0), (4, 0))
        self.assertEqual(path, [(0, 0), (1, 0), (2, 0), (3, 0), (4, 0)])
        self.assertEqual(space_time_astar(self.grid, (2, 2), (2, 2)), [(2, 2)])

    def test_vertex_constraint_costs_one_step(self):
        path = space_time_astar(self.grid, (0, 0), (4, 0), vertex={((2, 0), 2)})
        self.assertEqual(len(path) - 1, 5)
        self.assertNotEqual(path[2], (2, 0))

    def test_edge_constraint(self):
        edge = {((1, 0), (2, 0), 2)}
        path = space_time_astar(self.grid, (0, 0), (4, 0), edge=edge)
        self.assertEqual(len(path) - 1, 5)
        self.assertFalse(path[1] == (1, 0) and path[2] == (2, 0))

    def test_must_outlast_a_future_block_on_the_goal(self):
        path = space_time_astar(self.grid, (0, 0), (4, 0), vertex={((4, 0), 9)})
        self.assertEqual(len(path) - 1, 10)
        self.assertNotEqual(path[9], (4, 0))
        self.assertEqual(path[-1], (4, 0))

    def test_parked_robot(self):
        # A robot rests in the top corridor from t=1: go round the bottom.
        path = space_time_astar(self.grid, (0, 0), (4, 0), parked={(2, 0): 1})
        self.assertEqual(len(path) - 1, 8)
        self.assertNotIn((2, 0), path)
        # Parked on our goal: no path at all.
        self.assertIsNone(space_time_astar(self.grid, (0, 0), (4, 0), parked={(4, 0): 3}))
        # Parked on our start from t=0.
        self.assertIsNone(space_time_astar(self.grid, (0, 0), (4, 0), parked={(0, 0): 0}))

    def test_unreachable_goal(self):
        walled = GridMap([".#.", ".#.", ".#."])
        self.assertIsNone(space_time_astar(walled, (0, 0), (2, 2)))
        self.assertIsNone(space_time_astar(walled, (0, 0), (1, 1)))     # goal is a shelf

    def test_max_time(self):
        self.assertIsNone(space_time_astar(self.grid, (0, 0), (4, 0), max_time=3))
        self.assertIsNotNone(space_time_astar(self.grid, (0, 0), (4, 0), max_time=4))

    def test_boxed_in(self):
        corridor = GridMap(["..."])
        # Wherever it stands at t=1 is forbidden.
        vertex = {((0, 0), 1), ((1, 0), 1)}
        self.assertIsNone(space_time_astar(corridor, (0, 0), (2, 0), vertex=vertex))

    def test_matches_time_expanded_search_under_random_constraints(self):
        rng = random.Random(0)
        grid = warehouse_map(shelf_rows=2, shelf_cols=3)
        cells = grid.free_cells()
        solved = unsolved = 0
        for _ in range(300):
            start, goal = rng.sample(cells, 2)
            vertex = {(rng.choice(cells), rng.randint(1, 14)) for _ in range(rng.randint(0, 25))}
            edge = set()
            for _ in range(rng.randint(0, 15)):
                a = rng.choice(cells)
                edge.add((a, rng.choice(grid.neighbors(a)), rng.randint(1, 14)))
            parked = {rng.choice(cells): rng.randint(0, 10) for _ in range(rng.randint(0, 6))}
            path = space_time_astar(grid, start, goal, vertex, edge, parked)
            expected = time_expanded_cost(grid, start, goal, vertex, edge, parked, horizon=200)
            if expected is None:
                unsolved += 1
                self.assertIsNone(path)
                continue
            solved += 1
            self.assertIsNotNone(path)
            self.assertEqual(len(path) - 1, expected)
            assert_path_obeys(self, grid, path, start, goal, vertex, edge, parked)
        self.assertGreater(solved, 150)
        self.assertGreater(unsolved, 10)


if __name__ == "__main__":
    unittest.main()
