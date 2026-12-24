# Path planning algorithms

[![tests](https://github.com/Aakashluharpanchal/path-planning-algorithms/actions/workflows/test.yml/badge.svg)](https://github.com/Aakashluharpanchal/path-planning-algorithms/actions/workflows/test.yml)

Four classic planners on one occupancy grid, compared on the same maps:
**Dijkstra, A\*, Greedy Best-First Search and RRT**.

![The four planners on the same 60 x 60 map](docs/comparison.png)

*Shaded: the cells each search expanded (for RRT, its tree). Blue: the path found. Red: start, green: goal.*

## What the comparison shows

`python3 compare.py` runs every planner on 100 random 60 x 60 maps with 25 % obstacles. On the 87 maps where a path exists:

| Planner | Found a path | Path vs shortest | Cells expanded (RRT: tree nodes) | Time |
|---|---|---|---|---|
| Dijkstra | 100 % | 1.000 (optimal) | 2,671 | 6.3 ms |
| A\* | 100 % | 1.000 (optimal) | 1,190 | 2.9 ms |
| Greedy Best-First | 100 % | 1.183 | 176 | 0.5 ms |
| RRT | 69 % (5,000 steps) | 0.994 | 1,227 | 177 ms |

- **A\* finds the same shortest path as Dijkstra while expanding less than half the cells.** The Manhattan-distance heuristic never overestimates on a 4-connected grid, so A\* stays optimal.
- **Greedy Best-First is about 6 times faster than A\*** and expands about 7 times fewer cells, but its paths are 18 % longer on average, because it only looks at the distance still to go.
- **RRT** samples continuous space and can move diagonally, so its paths can be slightly shorter than the grid optimum. It is the slowest here, and it is not complete: on cluttered maps it often runs out of steps. Sampling planners pay off in high-dimensional spaces such as a robot arm's joints, not on small 2-D grids.

The times are from a laptop CPU in plain Python. Their ratios matter more than their size.

## How it is built

Dijkstra, A\* and Greedy Best-First are **one algorithm**, best-first search ([planners/search.py](planners/search.py)), with a different priority for each cell:

| Planner | Priority | Optimal? |
|---|---|---|
| Dijkstra | g, the cost so far | yes |
| A\* | g + h, where h is the Manhattan distance to the goal | yes, since h never overestimates |
| Greedy Best-First | h | no |

[RRT](planners/rrt.py) grows a tree towards random points, heading for the goal 10 % of the time. Every edge is checked against the obstacles along its whole length, not only at its end.

The [tests](tests/test_planners.py) check:
- Dijkstra and A\* against a breadth-first reference on 30 maps;
- that A\* never expands more cells than Dijkstra;
- that every path is valid and RRT never cuts through an obstacle;
- that a walled-off goal returns no path.

CI runs them on every push.

## Run it

```bash
pip install -r requirements.txt
python3 compare.py            # the table above and docs/comparison.png
pytest -q                     # 42 tests
```

```python
from planners import random_grid, astar
grid = random_grid(60, 60, 0.25, seed=1, keep_free=[(1, 1), (58, 58)])
result = astar(grid, (1, 1), (58, 58))
print(result.length, result.expanded)
```

## History

This repository brings together four single-file planners first written in January 2025 (their plots are in [docs/original](docs/original)). It rebuilds them on one shared grid, with one search core, a fair comparison and tests.

They are the grid-and-graph basics behind the motion planning in my [Robot Process Studio](https://github.com/Aakashluharpanchal/robot-process-studio), which plans with MoveIt 2 for six-axis arms.

Apache 2.0.

---

<sub><picture><source media="(prefers-color-scheme: dark)" srcset="https://raw.githubusercontent.com/Aakashluharpanchal/Aakashluharpanchal/main/brand/mark-dark.png"><img src="https://raw.githubusercontent.com/Aakashluharpanchal/Aakashluharpanchal/main/brand/mark-light.png" width="14" alt=""></picture> <b>Aakash Luharpanchal</b> · robotics engineer · maker of <a href="https://github.com/Aakashluharpanchal/robot-process-studio">Robot Process Studio</a> · <a href="https://aakashluharpanchal.github.io">aakashluharpanchal.github.io</a></sub>
