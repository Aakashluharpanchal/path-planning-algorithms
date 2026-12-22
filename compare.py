"""
Run the four planners on the same random maps and compare them.

    python3 compare.py                 # 100 maps, table + docs/comparison.png
    python3 compare.py --maps 20 --size 40 --obstacles 0.3
"""

import argparse
import time

import matplotlib
import numpy as np

from planners import astar, dijkstra, greedy_best_first, random_grid, rrt

GRID_PLANNERS = {"Dijkstra": dijkstra, "A*": astar, "Greedy Best-First": greedy_best_first}


def run_all(size, obstacles, seed):
    start, goal = (1, 1), (size - 2, size - 2)
    grid = random_grid(size, size, obstacles, seed, keep_free=(start, goal))
    out = {}
    for name, plan in GRID_PLANNERS.items():
        t = time.perf_counter()
        r = plan(grid, start, goal)
        out[name] = (r, time.perf_counter() - t)
    t = time.perf_counter()
    out["RRT"] = (rrt(grid, start, goal, seed=seed), time.perf_counter() - t)
    return grid, start, goal, out


def table(maps, size, obstacles):
    rows = {name: [] for name in list(GRID_PLANNERS) + ["RRT"]}
    solvable = 0
    for seed in range(maps):
        _, _, _, out = run_all(size, obstacles, seed)
        best = out["Dijkstra"][0].length
        if best is None:
            continue                               # no path exists: every planner agrees
        solvable += 1
        for name, (r, dt) in out.items():
            expanded = getattr(r, "expanded", len(getattr(r, "nodes", [])))
            rows[name].append((r.length is not None,
                               (r.length / best) if r.length else np.nan, expanded, dt * 1000))
    print(f"{solvable} solvable maps of {maps}, {size} x {size} cells, {obstacles:.0%} obstacles\n")
    print(f"{'planner':<20}{'found':>8}{'path / shortest':>18}{'cells or nodes':>16}{'time (ms)':>12}")
    for name, r in rows.items():
        a = np.array(r, dtype=float)
        print(f"{name:<20}{a[:, 0].mean():>8.0%}{np.nanmean(a[:, 1]):>18.3f}"
              f"{a[:, 2].mean():>16.0f}{a[:, 3].mean():>12.2f}")


def figure(size, obstacles, seed, path):
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    grid, start, goal, out = run_all(size, obstacles, seed)
    fig, axes = plt.subplots(1, 4, figsize=(16, 4.8))
    for ax, (name, (r, dt)) in zip(axes, out.items()):
        ax.imshow(grid.cells, cmap="Greys", origin="lower", vmin=0, vmax=1.6)
        if name == "RRT":
            n = np.asarray(r.nodes)
            for i, p in enumerate(r.parents):
                if p >= 0:
                    ax.plot(n[[p, i], 0], n[[p, i], 1], color="#9bb7d4", lw=0.6)
            words = f"{len(r.nodes)} tree nodes"
        else:
            v = np.asarray(r.visited)
            ax.scatter(v[:, 0], v[:, 1], s=4, color="#9bb7d4", marker="s", lw=0)
            words = f"{r.expanded} cells expanded"
        if r.path:
            p = np.asarray(r.path)
            ax.plot(p[:, 0], p[:, 1], color="#1f5fbf", lw=2.2)
        ax.plot(*start, "o", color="#d1495b", ms=7)
        ax.plot(*goal, "o", color="#2e933c", ms=7)
        ax.set_title(f"{name}\nlength {r.length:.0f}, {words}" if r.path else f"{name}: no path",
                     fontsize=11)
        ax.set_xticks([]), ax.set_yticks([])
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    print("figure:", path)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--maps", type=int, default=100)
    ap.add_argument("--size", type=int, default=60)
    ap.add_argument("--obstacles", type=float, default=0.25)
    ap.add_argument("--figure-seed", type=int, default=1)
    a = ap.parse_args()
    table(a.maps, a.size, a.obstacles)
    figure(a.size, a.obstacles, a.figure_seed, "docs/comparison.png")
