"""Plan one warehouse instance, print it, and save an animation.

    python3 run_demo.py                       # 8 robots, writes docs/warehouse.gif
    python3 run_demo.py --robots 6 --seed 2 --no-gif
"""
from __future__ import annotations

import argparse
import os

from mapf import cbs, position_at, prioritized, random_instance, validate, warehouse_map

HERE = os.path.dirname(os.path.abspath(__file__))
LABELS = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ"


def snapshot(grid, paths, t: int) -> str:
    return grid.render({position_at(p, t): LABELS[i % len(LABELS)] for i, p in enumerate(paths)})


def save_gif(grid, starts, goals, paths, out: str, substeps: int = 5, fps: int = 12) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter
    from matplotlib.patches import Circle, Rectangle

    colors = plt.get_cmap("tab10").colors
    horizon = max(len(p) for p in paths) - 1
    fig, ax = plt.subplots(figsize=(grid.width * 0.4, grid.height * 0.4 + 0.45))
    ax.set_xlim(0, grid.width)
    ax.set_ylim(grid.height, 0)
    ax.set_aspect("equal")
    ax.axis("off")
    for y in range(grid.height):
        for x in range(grid.width):
            face = "#f4f4f1" if grid.free((x, y)) else "#3b4252"
            ax.add_patch(Rectangle((x, y), 1, 1, facecolor=face, edgecolor="#ffffff", linewidth=0.8))
    for i, goal in enumerate(goals):
        ax.add_patch(Rectangle((goal[0] + 0.14, goal[1] + 0.14), 0.72, 0.72, fill=False,
                               edgecolor=colors[i % len(colors)], linewidth=2.0))
    robots, labels = [], []
    for i, start in enumerate(starts):
        circle = Circle((start[0] + 0.5, start[1] + 0.5), 0.34, facecolor=colors[i % len(colors)],
                        edgecolor="#222222", linewidth=0.8, zorder=3)
        ax.add_patch(circle)
        robots.append(circle)
        labels.append(ax.text(start[0] + 0.5, start[1] + 0.5, str(i), ha="center", va="center",
                              fontsize=8, color="#ffffff", zorder=4))
    title = ax.set_title("", fontsize=10)

    hold = fps                                   # pause one second on the last frame
    total = horizon * substeps + 1 + hold

    def draw(frame: int):
        frame = min(frame, horizon * substeps)
        t, part = divmod(frame, substeps)
        blend = part / substeps
        for i, path in enumerate(paths):
            a, b = position_at(path, t), position_at(path, t + 1)
            x = a[0] + (b[0] - a[0]) * blend + 0.5
            y = a[1] + (b[1] - a[1]) * blend + 0.5
            robots[i].center = (x, y)
            labels[i].set_position((x, y))
        title.set_text("%d robots, conflict-free   t = %d / %d" % (len(paths), t, horizon))
        return robots + labels + [title]

    fig.subplots_adjust(left=0.01, right=0.99, bottom=0.01, top=0.91)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    FuncAnimation(fig, draw, frames=total, blit=False).save(out, writer=PillowWriter(fps=fps), dpi=80)
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--robots", type=int, default=8)
    parser.add_argument("--seed", type=int, default=33)
    parser.add_argument("--max-nodes", type=int, default=5000)
    parser.add_argument("--no-gif", action="store_true", help="skip the animation (no matplotlib needed)")
    args = parser.parse_args()

    grid = warehouse_map()
    starts, goals = random_instance(grid, args.robots, args.seed)
    best = cbs(grid, starts, goals, max_nodes=args.max_nodes)
    fast = prioritized(grid, starts, goals)
    alone = sum(grid.distances_to(g)[s] for s, g in zip(starts, goals))

    print("Each robot alone (lower bound): %d" % alone)
    print("Prioritized planning:           %s" % ("failed" if fast is None else fast.cost))
    if best is None:
        print("CBS: no solution within %d nodes" % args.max_nodes)
        return
    print("CBS (optimal):                  %d   after %d search nodes" % (best.cost, best.nodes_expanded))
    problems = validate(grid, starts, goals, best.paths)
    print("Validator: %s" % ("plan is collision-free" if not problems else problems))
    print("\nt = 0\n%s\n" % snapshot(grid, best.paths, 0))
    last = max(len(p) for p in best.paths) - 1
    print("t = %d\n%s" % (last, snapshot(grid, best.paths, last)))
    if not args.no_gif:
        out = os.path.join(HERE, "docs", "warehouse.gif")
        save_gif(grid, starts, goals, best.paths, out)
        print("\nwrote", out)


if __name__ == "__main__":
    main()
