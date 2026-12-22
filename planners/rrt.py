"""
RRT (Rapidly-exploring Random Tree): grow a tree from the start towards
random points (towards the goal with probability goal_bias), never letting
an edge cross an obstacle. Fast in open space; the path is not optimal.
"""

from dataclasses import dataclass
from typing import List, Optional, Tuple

import numpy as np

from .grid import Grid

Point = Tuple[float, float]


@dataclass
class Tree:
    path: Optional[List[Point]]                   # start .. goal, or None
    nodes: List[Point]
    parents: List[int]                            # parents[i]: index of node i's parent (-1: root)

    @property
    def length(self) -> Optional[float]:
        if self.path is None:
            return None
        p = np.asarray(self.path)
        return float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum())


def rrt(grid: Grid, start: Point, goal: Point, seed: int, max_iter: int = 5000,
        step: float = 3.0, goal_bias: float = 0.1) -> Tree:
    rng = np.random.default_rng(seed)
    nodes = np.empty((max_iter + 2, 2))
    nodes[0] = start
    parents = [-1]
    count = 1
    goal_p = np.asarray(goal, float)
    for _ in range(max_iter):
        target = goal_p if rng.random() < goal_bias else \
            rng.random(2) * (grid.width - 1, grid.height - 1)
        near = int(np.argmin(np.linalg.norm(nodes[:count] - target, axis=1)))
        d = target - nodes[near]
        dist = float(np.linalg.norm(d))
        if dist < 1e-9:
            continue
        new = nodes[near] + d * min(1.0, step / dist)
        if not grid.segment_free(nodes[near], new):
            continue
        nodes[count] = new
        parents.append(near)
        count += 1
        if np.linalg.norm(goal_p - new) <= step and grid.segment_free(new, goal_p):
            nodes[count] = goal_p
            parents.append(count - 1)
            count += 1
            path, i = [], count - 1
            while i != -1:
                path.append(tuple(nodes[i]))
                i = parents[i]
            return Tree(path[::-1], [tuple(n) for n in nodes[:count]], parents)
    return Tree(None, [tuple(n) for n in nodes[:count]], parents)
