"""Compare CBS with prioritized planning on random warehouse instances.

    python3 run_bench.py                    # the table in the README, about a minute
    python3 run_bench.py --instances 5 --robots 2 4 6
"""
from __future__ import annotations

import argparse
import json
import os
import time

from mapf import cbs, prioritized, random_instance, validate, warehouse_map

HERE = os.path.dirname(os.path.abspath(__file__))


def run(robot_counts, instances, max_nodes):
    grid = warehouse_map()
    rows = []
    for robots in robot_counts:
        cbs_solved = pri_solved = both = 0
        cbs_cost = pri_cost = lower_bound = 0
        nodes = 0
        cbs_seconds = pri_seconds = 0.0
        for seed in range(instances):
            starts, goals = random_instance(grid, robots, seed)

            began = time.perf_counter()
            best = cbs(grid, starts, goals, max_nodes=max_nodes)
            cbs_seconds += time.perf_counter() - began

            began = time.perf_counter()
            fast = prioritized(grid, starts, goals)
            pri_seconds += time.perf_counter() - began

            for solution in (best, fast):
                if solution is not None:
                    problems = validate(grid, starts, goals, solution.paths)
                    if problems:
                        raise AssertionError("invalid plan for seed %d: %s" % (seed, problems))
            cbs_solved += best is not None
            pri_solved += fast is not None
            if best is not None:
                nodes += best.nodes_expanded
            if best is not None and fast is not None:
                both += 1
                cbs_cost += best.cost
                pri_cost += fast.cost
                lower_bound += sum(grid.distances_to(g)[s] for s, g in zip(starts, goals))
        rows.append({
            "robots": robots,
            "instances": instances,
            "cbs_solved": cbs_solved,
            "prioritized_solved": pri_solved,
            "both_solved": both,
            "cbs_mean_cost": cbs_cost / both if both else None,
            "prioritized_mean_cost": pri_cost / both if both else None,
            "alone_mean_cost": lower_bound / both if both else None,
            "cbs_mean_nodes": nodes / cbs_solved if cbs_solved else None,
            "cbs_ms": 1000.0 * cbs_seconds / instances,
            "prioritized_ms": 1000.0 * pri_seconds / instances,
        })
    return rows


def fmt(value, pattern="%.1f"):
    return "n/a" if value is None else pattern % value


def report(rows, max_nodes) -> str:
    lines = [
        "| Robots | CBS solved | Prioritized solved | CBS cost | Prioritized cost | Extra cost | CBS nodes | CBS time (ms) | Prioritized time (ms) |",
        "|---|---|---|---|---|---|---|---|---|",
    ]
    for r in rows:
        extra = None
        if r["both_solved"]:
            extra = 100.0 * (r["prioritized_mean_cost"] / r["cbs_mean_cost"] - 1.0)
        lines.append("| %d | %d/%d | %d/%d | %s | %s | %s | %s | %s | %s |" % (
            r["robots"], r["cbs_solved"], r["instances"], r["prioritized_solved"], r["instances"],
            fmt(r["cbs_mean_cost"]), fmt(r["prioritized_mean_cost"]), fmt(extra, "+%.1f%%"),
            fmt(r["cbs_mean_nodes"]), fmt(r["cbs_ms"]), fmt(r["prioritized_ms"], "%.2f")))
    lines += [
        "",
        "Costs are the mean sum of costs over the instances both planners solved. "
        "CBS gives up after %d search nodes. Every plan was checked by the independent validator." % max_nodes,
    ]
    return "\n".join(lines) + "\n"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--robots", type=int, nargs="+", default=[2, 4, 6, 8, 10, 12])
    parser.add_argument("--instances", type=int, default=25, help="random instances per robot count")
    parser.add_argument("--max-nodes", type=int, default=2000, help="CBS node limit per instance")
    args = parser.parse_args()
    if args.instances < 1 or args.max_nodes < 1 or min(args.robots) < 1:
        parser.error("--instances, --max-nodes and --robots must be positive")

    rows = run(args.robots, args.instances, args.max_nodes)
    text = report(rows, args.max_nodes)
    print(text)
    os.makedirs(os.path.join(HERE, "results"), exist_ok=True)
    with open(os.path.join(HERE, "results", "benchmark.md"), "w") as f:
        f.write(text)
    with open(os.path.join(HERE, "results", "benchmark.json"), "w") as f:
        json.dump(rows, f, indent=1)


if __name__ == "__main__":
    main()
