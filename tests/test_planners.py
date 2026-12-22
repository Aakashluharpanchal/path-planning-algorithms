import numpy as np
import pytest

from planners import Grid, astar, dijkstra, greedy_best_first, random_grid, rrt


def bfs_length(grid, start, goal):
    """Shortest 4-connected path by breadth-first search: the reference."""
    from collections import deque
    seen, q = {start: 0}, deque([start])
    while q:
        c = q.popleft()
        for n in grid.neighbours(c):
            if n not in seen:
                seen[n] = seen[c] + 1
                q.append(n)
    return seen.get(goal)


def valid(grid, path, start, goal):
    return path[0] == start and path[-1] == goal and all(grid.free(c) for c in path) and \
        all(abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1 for a, b in zip(path, path[1:]))


@pytest.mark.parametrize("seed", range(30))
def test_dijkstra_and_astar_are_optimal_and_astar_expands_less(seed):
    s, g = (1, 1), (38, 38)
    grid = random_grid(40, 40, 0.28, seed, keep_free=(s, g))
    best = bfs_length(grid, s, g)
    d, a, gr = dijkstra(grid, s, g), astar(grid, s, g), greedy_best_first(grid, s, g)
    if best is None:
        assert d.path is a.path is gr.path is None
        return
    assert d.length == a.length == best
    assert a.expanded <= d.expanded
    assert valid(grid, d.path, s, g) and valid(grid, a.path, s, g) and valid(grid, gr.path, s, g)
    assert gr.length >= best                       # found, but not necessarily shortest


def test_blocked_goal_has_no_path():
    cells = np.zeros((5, 5), np.uint8)
    cells[:, 2] = 1                                # a wall
    grid = Grid(cells)
    for plan in (dijkstra, astar, greedy_best_first):
        assert plan(grid, (0, 0), (4, 4)).path is None
    assert rrt(grid, (0, 0), (4, 4), seed=0, max_iter=500).path is None


@pytest.mark.parametrize("seed", range(10))
def test_rrt_path_never_crosses_an_obstacle(seed):
    s, g = (1, 1), (38, 38)
    grid = random_grid(40, 40, 0.15, seed, keep_free=(s, g))
    t = rrt(grid, s, g, seed=seed)
    if t.path is not None:
        assert np.allclose(t.path[0], s) and np.allclose(t.path[-1], g)
        assert all(grid.segment_free(a, b) for a, b in zip(t.path, t.path[1:]))


def test_same_seed_same_map():
    assert np.array_equal(random_grid(20, 20, 0.3, 5).cells, random_grid(20, 20, 0.3, 5).cells)
