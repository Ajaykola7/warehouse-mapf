# warehouse-mapf

Multi-robot path finding for a warehouse floor. Given a map and a start and goal for every robot, it finds paths so that no two robots are ever in the same cell or swap places, and the total travel time is as small as it can be.

![Eight robots crossing a warehouse](docs/warehouse.gif)

Eight robots, each heading for the square of its own colour. This plan is optimal: 79 steps in total against 70 if every robot had the floor to itself. The simple one-robot-at-a-time planner fails on this instance.

## The two planners

| | Conflict-Based Search (CBS) | Prioritized planning |
|---|---|---|
| Idea | Plan every robot alone. Find the first collision. Branch: forbid one robot from that cell at that time, or forbid the other. Explore the cheapest branch first. | Plan robots one after another. Each treats the earlier robots as moving obstacles. |
| Optimal | Yes, for the sum of travel times | No |
| Always finds a plan if one exists | Yes, given enough time | No: an early robot never makes room for a later one |
| Speed | Grows quickly with the number of conflicts | A few milliseconds |
| Code | `mapf/cbs.py` | `mapf/prioritized.py` |

Both sit on the same low-level search, space-time A* (`mapf/astar.py`): A* over (cell, time) with waiting allowed, where some cells and moves are forbidden at some times.

## Results

`python3 run_bench.py`: 25 random instances per robot count on a 19x10 warehouse with one-cell aisles.

| Robots | CBS solved | Prioritized solved | CBS cost | Prioritized cost | Extra cost | CBS nodes | CBS time (ms) | Prioritized time (ms) |
|---|---|---|---|---|---|---|---|---|
| 2 | 25/25 | 25/25 | 19.6 | 19.6 | +0.0% | 0.1 | 0.2 | 0.16 |
| 4 | 25/25 | 25/25 | 40.5 | 41.0 | +1.1% | 1.6 | 0.7 | 0.33 |
| 6 | 25/25 | 25/25 | 61.2 | 65.0 | +6.3% | 10.5 | 3.4 | 0.59 |
| 8 | 21/25 | 25/25 | 80.5 | 84.3 | +4.8% | 126.9 | 147.7 | 0.84 |
| 10 | 18/25 | 22/25 | 100.6 | 108.3 | +7.7% | 414.0 | 299.7 | 2.90 |
| 12 | 6/25 | 25/25 | 129.5 | 137.7 | +6.3% | 299.3 | 649.7 | 1.69 |

Costs are the mean total travel time over the instances both planners solved. CBS gives up after 2000 search nodes. Times are from one laptop in pure Python.

What the table shows:

- **Up to 6 robots, CBS is optimal and still fast**: 25 of 25 solved in a few milliseconds.
- **Then it hits the wall.** At 12 robots it finishes only 6 of 25 within the node limit. That is the known cost of plain CBS in narrow aisles, and why production planners use bounded-suboptimal variants.
- **Prioritized planning is quick and close**, 1% to 8% worse than optimal, but it failed outright on 3 of the 25 ten-robot instances.

## Quick start

Python 3.9+. The planners use only the standard library. The animation needs Matplotlib and Pillow.

```bash
python3 -m unittest discover -s tests -t .    # 41 tests, under a second
python3 run_demo.py --no-gif                  # plan one instance and print it
python3 run_bench.py                          # the table above, about 30 seconds

pip install -r requirements.txt
python3 run_demo.py                           # also writes docs/warehouse.gif
```

```python
from mapf import GridMap, cbs, prioritized, validate

grid = GridMap([
    "....",
    "#.##",       # a one-cell pocket under the corridor
])
starts = [(0, 0), (3, 0)]
goals = [(3, 0), (0, 0)]      # the two robots must pass each other

solution = cbs(grid, starts, goals)
print(solution.cost)                  # 8: one robot ducks into the pocket
print(solution.paths[0])              # [(0, 0), (1, 0), (1, 1), (1, 0), (2, 0), (3, 0)]
print(validate(grid, starts, goals, solution.paths))    # []: no problems
print(prioritized(grid, starts, goals))                 # None: robot 0 blocks robot 1 for good
```

## How I know the answers are right

- **An independent validator** (`mapf/validate.py`) shares no code with the planners. It checks starts, goals, legal moves, shelves, same-cell collisions, swaps, and robots driving over one that has already parked. The benchmark runs it on every plan.
- **An exhaustive solver** (`mapf/reference.py`) searches the joint state of all robots. It is exponential, so it only works on tiny maps, but there it gives the true optimum. CBS matches it on 60 random two-robot instances and 8 three-robot instances.
- **The low-level search** is compared with a separately written time-expanded flood fill under 300 random sets of constraints.
- Robots that finish early keep occupying their goal, and waiting on your own goal before being pushed off it still counts as travel time. Both cases have their own tests.

## Layout

```
mapf/grid.py          grid map, neighbours, distances, warehouse generator
mapf/astar.py         space-time A* with vertex, edge and parked-robot constraints
mapf/cbs.py           Conflict-Based Search and conflict detection
mapf/prioritized.py   prioritized planning baseline
mapf/validate.py      independent plan checker
mapf/reference.py     exhaustive optimal solver for tiny instances
mapf/scenarios.py     seeded random instances
run_bench.py          benchmark table
run_demo.py           one instance, printed and animated
tests/                41 unit tests
```

## Limits

- Robots move one cell per time step on a 4-connected grid, all at the same speed. No turning cost, acceleration or robot size.
- This is plain CBS. The well-known speed-ups (conflict prioritisation, bypassing, symmetry reasoning, bounded-suboptimal search) are not implemented.
- One-shot planning: every robot has one goal. A real warehouse hands out new tasks continuously.

## How it was built

Built with [Claude Code](https://claude.com/claude-code), an AI coding agent, as a pair programmer. Every number in this README comes from running the code in this repository.

## License

MIT. See [LICENSE](LICENSE).
