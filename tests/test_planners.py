import random
import unittest

from mapf import (
    GridMap,
    cbs,
    find_conflicts,
    optimal_sum_of_costs,
    prioritized,
    random_instance,
    sum_of_costs,
    validate,
    warehouse_map,
)

POCKET = GridMap([
    "....",
    "#.##",
])


class Conflicts(unittest.TestCase):
    def test_none(self):
        self.assertEqual(find_conflicts([[(0, 0), (1, 0)], [(0, 1), (1, 1)]]), [])

    def test_vertex(self):
        paths = [[(0, 0), (1, 0)], [(2, 0), (1, 0)]]
        self.assertEqual(find_conflicts(paths), [("vertex", 0, 1, (1, 0), 1)])

    def test_swap(self):
        paths = [[(0, 0), (1, 0)], [(1, 0), (0, 0)]]
        self.assertEqual(find_conflicts(paths), [("edge", 0, 1, (0, 0), (1, 0), 1)])

    def test_following_is_allowed(self):
        self.assertEqual(find_conflicts([[(0, 0), (1, 0), (2, 0)], [(1, 0), (2, 0), (3, 0)]]), [])

    def test_resting_robot_still_occupies_its_goal(self):
        paths = [[(0, 0)], [(2, 0), (1, 0), (0, 0)]]
        self.assertEqual(find_conflicts(paths), [("vertex", 0, 1, (0, 0), 2)])

    def test_earliest_first(self):
        paths = [[(0, 0), (1, 0), (2, 0), (3, 0)], [(5, 5), (1, 0), (9, 9), (3, 0)]]
        self.assertEqual([c[-1] for c in find_conflicts(paths)], [1, 3])


class Validator(unittest.TestCase):
    def setUp(self):
        self.grid = GridMap(["...", ".#.", "..."])
        self.starts = [(0, 0), (2, 2)]
        self.goals = [(2, 0), (0, 2)]
        self.good = [[(0, 0), (1, 0), (2, 0)], [(2, 2), (1, 2), (0, 2)]]

    def problems(self, paths):
        return validate(self.grid, self.starts, self.goals, paths)

    def test_accepts_a_good_plan(self):
        self.assertEqual(self.problems(self.good), [])

    def test_catches_each_kind_of_defect(self):
        self.assertTrue(self.problems([self.good[0]]))                                           # a path is missing
        self.assertTrue(self.problems([[(1, 0), (2, 0)], self.good[1]]))                         # wrong start
        self.assertTrue(self.problems([[(0, 0), (1, 0)], self.good[1]]))                         # wrong goal
        self.assertTrue(self.problems([[(0, 0), (2, 0)], self.good[1]]))                         # jump
        self.assertTrue(self.problems([[(0, 0), (1, 1), (2, 0)], self.good[1]]))                 # diagonal move
        self.assertTrue(self.problems([[], self.good[1]]))                                       # empty
        through_shelf = [[(0, 0), (0, 1), (1, 1), (2, 1), (2, 0)], self.good[1]]
        self.assertTrue(any("blocked" in p for p in self.problems(through_shelf)))

    def test_catches_collisions(self):
        grid = GridMap(["..."])
        head_on = [[(0, 0), (1, 0), (2, 0)], [(2, 0), (1, 0), (0, 0)]]
        found = validate(grid, [(0, 0), (2, 0)], [(2, 0), (0, 0)], head_on)
        self.assertTrue(any("collide" in p for p in found))
        swap = [[(0, 0), (1, 0)], [(1, 0), (0, 0)]]
        found = validate(grid, [(0, 0), (1, 0)], [(1, 0), (0, 0)], swap)
        self.assertTrue(any("swap" in p for p in found))
        # Driving over a robot that has already finished.
        over = [[(1, 0)], [(0, 0), (1, 0), (2, 0)]]
        found = validate(grid, [(1, 0), (0, 0)], [(1, 0), (2, 0)], over)
        self.assertTrue(any("collide" in p for p in found))


class CBS(unittest.TestCase):
    def check(self, grid, starts, goals, solution):
        self.assertEqual(validate(grid, starts, goals, solution.paths), [])
        self.assertEqual(solution.cost, sum_of_costs(solution.paths))
        self.assertEqual(find_conflicts(solution.paths), [])

    def test_single_robot_takes_the_shortest_path(self):
        grid = warehouse_map()
        solution = cbs(grid, [(0, 0)], [(18, 9)])
        self.assertEqual(solution.cost, 27)
        self.assertEqual(solution.nodes_expanded, 0)
        self.check(grid, [(0, 0)], [(18, 9)], solution)

    def test_robots_that_do_not_interact(self):
        grid = GridMap(["....", "....", "...."])
        starts, goals = [(0, 0), (0, 2)], [(3, 0), (3, 2)]
        solution = cbs(grid, starts, goals)
        self.assertEqual(solution.cost, 6)
        self.assertEqual(solution.nodes_expanded, 0)

    def test_head_on_with_a_passing_place(self):
        starts, goals = [(0, 0), (3, 0)], [(3, 0), (0, 0)]
        solution = cbs(POCKET, starts, goals)
        self.assertIsNotNone(solution)
        self.check(POCKET, starts, goals, solution)
        self.assertEqual(solution.cost, optimal_sum_of_costs(POCKET, starts, goals))
        self.assertEqual(solution.cost, 8)      # one robot ducks into the pocket
        self.assertGreater(solution.nodes_expanded, 0)

    def test_swap_round_a_block(self):
        grid = GridMap(["..", ".."])
        starts, goals = [(0, 0), (1, 0)], [(1, 0), (0, 0)]
        solution = cbs(grid, starts, goals)
        self.check(grid, starts, goals, solution)
        self.assertEqual(solution.cost, optimal_sum_of_costs(grid, starts, goals))

    def test_impossible_swap_gives_up(self):
        corridor = GridMap(["..."])
        starts, goals = [(0, 0), (2, 0)], [(2, 0), (0, 0)]
        self.assertIsNone(optimal_sum_of_costs(corridor, starts, goals))
        self.assertIsNone(cbs(corridor, starts, goals, max_nodes=300))

    def test_unreachable_goal(self):
        walled = GridMap([".#.", ".#.", ".#."])
        self.assertIsNone(cbs(walled, [(0, 0)], [(2, 2)]))

    def test_goal_on_another_robots_route(self):
        # Robot 0 finishes early in the corridor robot 1 must pass through.
        grid = GridMap([".....", "##.##"])
        starts, goals = [(1, 0), (0, 0)], [(2, 0), (4, 0)]
        solution = cbs(grid, starts, goals)
        self.assertIsNotNone(solution)
        self.check(grid, starts, goals, solution)
        self.assertEqual(solution.cost, optimal_sum_of_costs(grid, starts, goals))

    def test_matches_exhaustive_search_two_robots(self):
        rng = random.Random(1)
        compared = unsolvable = 0
        for trial in range(60):
            rows = ["".join("#" if rng.random() < 0.2 else "." for _ in range(4)) for _ in range(4)]
            grid = GridMap(rows)
            try:
                starts, goals = random_instance(grid, 2, seed=trial)
            except ValueError:
                continue
            expected = optimal_sum_of_costs(grid, starts, goals)
            solution = cbs(grid, starts, goals, max_nodes=400)
            if expected is None:
                unsolvable += 1
                self.assertIsNone(solution)
                continue
            compared += 1
            self.assertIsNotNone(solution, "CBS missed a solvable instance: %s %s %s" % (rows, starts, goals))
            self.check(grid, starts, goals, solution)
            self.assertEqual(solution.cost, expected, "%s %s %s" % (rows, starts, goals))
        self.assertGreater(compared, 40)

    def test_matches_exhaustive_search_three_robots(self):
        grid = GridMap(["...", "...", "..."])
        for seed in range(8):
            starts, goals = random_instance(grid, 3, seed=seed)
            solution = cbs(grid, starts, goals, max_nodes=3000)
            self.assertIsNotNone(solution)
            self.check(grid, starts, goals, solution)
            self.assertEqual(solution.cost, optimal_sum_of_costs(grid, starts, goals))

    def test_warehouse_instances_are_valid_and_bounded_below(self):
        grid = warehouse_map()
        for seed in range(12):
            starts, goals = random_instance(grid, 5, seed=seed)
            solution = cbs(grid, starts, goals, max_nodes=2000)
            self.assertIsNotNone(solution)
            self.check(grid, starts, goals, solution)
            alone = sum(grid.distances_to(g)[s] for s, g in zip(starts, goals))
            self.assertGreaterEqual(solution.cost, alone)

    def test_same_input_same_output(self):
        grid = warehouse_map()
        starts, goals = random_instance(grid, 6, seed=3)
        a, b = cbs(grid, starts, goals), cbs(grid, starts, goals)
        self.assertEqual(a.paths, b.paths)
        self.assertEqual(a.nodes_expanded, b.nodes_expanded)

    def test_rejects_bad_instances(self):
        grid = GridMap(["..#", "..."])
        with self.assertRaises(ValueError):
            cbs(grid, [(0, 0), (0, 0)], [(1, 0), (1, 1)])       # shared start
        with self.assertRaises(ValueError):
            cbs(grid, [(0, 0), (1, 0)], [(1, 1), (1, 1)])       # shared goal
        with self.assertRaises(ValueError):
            cbs(grid, [(2, 0)], [(0, 0)])                       # start on a shelf
        with self.assertRaises(ValueError):
            cbs(grid, [(0, 0)], [(5, 5)])                       # goal off the map
        with self.assertRaises(ValueError):
            cbs(grid, [(0, 0)], [(1, 0), (1, 1)])               # lengths differ
        with self.assertRaises(ValueError):
            cbs(grid, [], [])


class Prioritized(unittest.TestCase):
    def test_valid_and_never_better_than_cbs(self):
        grid = warehouse_map()
        both = 0
        for seed in range(25):
            starts, goals = random_instance(grid, 5, seed=seed)
            fast = prioritized(grid, starts, goals)
            best = cbs(grid, starts, goals, max_nodes=2000)
            if fast is not None:
                self.assertEqual(validate(grid, starts, goals, fast.paths), [])
                self.assertEqual(fast.cost, sum_of_costs(fast.paths))
            if fast is not None and best is not None:
                both += 1
                self.assertLessEqual(best.cost, fast.cost)
        self.assertGreater(both, 15)

    def test_order_matters(self):
        starts, goals = [(0, 0), (3, 0)], [(3, 0), (0, 0)]
        # Robot 0 first: it drives straight through and robot 1 has nowhere to go.
        self.assertIsNone(prioritized(POCKET, starts, goals))
        # Robot 1 first: robot 0 can duck into the pocket.
        solution = prioritized(POCKET, starts, goals, order=[1, 0])
        self.assertIsNotNone(solution)
        self.assertEqual(validate(POCKET, starts, goals, solution.paths), [])
        self.assertEqual(solution.cost, 8)

    def test_rejects_bad_order(self):
        with self.assertRaises(ValueError):
            prioritized(POCKET, [(0, 0), (3, 0)], [(3, 0), (0, 0)], order=[0, 0])


class Reference(unittest.TestCase):
    def test_single_robot(self):
        grid = GridMap([".....", ".###.", "....."])
        self.assertEqual(optimal_sum_of_costs(grid, [(2, 0)], [(2, 2)]), 6)
        self.assertEqual(optimal_sum_of_costs(grid, [(2, 0)], [(2, 0)]), 0)

    def test_waiting_on_the_goal_still_costs(self):
        # Robot 0 starts on its goal but must step aside to let robot 1 through,
        # then come back. Its cost is the time it finally settles, not zero.
        grid = GridMap(["...", "#.#"])
        starts, goals = [(1, 0), (0, 0)], [(1, 0), (2, 0)]
        self.assertEqual(optimal_sum_of_costs(grid, starts, goals), 4)
        solution = cbs(grid, starts, goals)
        self.assertEqual(solution.cost, 4)
        self.assertEqual(validate(grid, starts, goals, solution.paths), [])

    def test_random_instance_is_seeded_and_distinct(self):
        grid = warehouse_map()
        a = random_instance(grid, 8, seed=4)
        self.assertEqual(a, random_instance(grid, 8, seed=4))
        self.assertNotEqual(a, random_instance(grid, 8, seed=5))
        self.assertEqual(len(set(a[0])), 8)
        self.assertEqual(len(set(a[1])), 8)
        with self.assertRaises(ValueError):
            random_instance(GridMap(["..."]), 4, seed=0)
        with self.assertRaises(ValueError):
            random_instance(grid, 0, seed=0)


if __name__ == "__main__":
    unittest.main()
