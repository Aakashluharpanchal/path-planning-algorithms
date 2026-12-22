"""
Dijkstra, A* and Greedy Best-First Search are one algorithm: best-first
search over the grid. They differ only in the priority of a cell:

    Dijkstra            g         (cost so far)            optimal, explores widely
    A*                  g + h     (h: Manhattan distance)  optimal, explores less
    Greedy Best-First   h                                  fast, not optimal
"""

import heapq
import itertools
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional

from .grid import Cell, Grid


@dataclass
class Result:
    path: Optional[List[Cell]]                    # start .. goal, or None
    expanded: int                                 # cells taken off the queue
    visited: List[Cell] = field(default_factory=list)

    @property
    def length(self) -> Optional[int]:
        return None if self.path is None else len(self.path) - 1


def manhattan(a: Cell, b: Cell) -> int:
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def best_first(grid: Grid, start: Cell, goal: Cell,
               priority: Callable[[int, int], float]) -> Result:
    """Search from start to goal; priority(g, h) orders the queue."""
    if not (grid.free(start) and grid.free(goal)):
        return Result(None, 0)
    tie = itertools.count()                       # equal priorities: first in, first out
    g: Dict[Cell, int] = {start: 0}
    parent: Dict[Cell, Cell] = {}
    queue = [(priority(0, manhattan(start, goal)), next(tie), start)]
    done = set()
    visited: List[Cell] = []
    while queue:
        _, _, cell = heapq.heappop(queue)
        if cell in done:
            continue                              # an older, worse entry
        done.add(cell)
        visited.append(cell)
        if cell == goal:
            path = [cell]
            while path[-1] != start:
                path.append(parent[path[-1]])
            return Result(path[::-1], len(done), visited)
        for n in grid.neighbours(cell):
            cost = g[cell] + 1
            if n not in done and cost < g.get(n, 1 << 60):
                g[n], parent[n] = cost, cell
                heapq.heappush(queue, (priority(cost, manhattan(n, goal)), next(tie), n))
    return Result(None, len(done), visited)


def dijkstra(grid: Grid, start: Cell, goal: Cell) -> Result:
    return best_first(grid, start, goal, lambda g, h: g)


def astar(grid: Grid, start: Cell, goal: Cell) -> Result:
    return best_first(grid, start, goal, lambda g, h: g + h)


def greedy_best_first(grid: Grid, start: Cell, goal: Cell) -> Result:
    return best_first(grid, start, goal, lambda g, h: h)
