"""An occupancy grid: 0 is free, 1 is an obstacle. Cells are (x, y)."""

from dataclasses import dataclass
from typing import Iterator, Tuple

import numpy as np

Cell = Tuple[int, int]
MOVES = ((1, 0), (-1, 0), (0, 1), (0, -1))     # 4-connected, each step costs 1


@dataclass
class Grid:
    cells: np.ndarray                             # shape (height, width)

    @property
    def width(self) -> int:
        return self.cells.shape[1]

    @property
    def height(self) -> int:
        return self.cells.shape[0]

    def free(self, c: Cell) -> bool:
        x, y = c
        return 0 <= x < self.width and 0 <= y < self.height and self.cells[y, x] == 0

    def neighbours(self, c: Cell) -> Iterator[Cell]:
        for dx, dy in MOVES:
            n = (c[0] + dx, c[1] + dy)
            if self.free(n):
                yield n

    def segment_free(self, a, b) -> bool:
        """True when the straight line a-b crosses no obstacle (sampled at 1/4 cell)."""
        a, b = np.asarray(a, float), np.asarray(b, float)
        steps = max(1, int(np.ceil(4 * np.linalg.norm(b - a))))
        for t in np.linspace(0.0, 1.0, steps + 1):
            x, y = np.rint(a + t * (b - a)).astype(int)
            if not self.free((int(x), int(y))):
                return False
        return True


def random_grid(width: int, height: int, obstacle_prob: float, seed: int,
                keep_free=()) -> Grid:
    """A random map, the same for the same seed; the cells in keep_free stay free."""
    rng = np.random.default_rng(seed)
    cells = (rng.random((height, width)) < obstacle_prob).astype(np.uint8)
    for x, y in keep_free:
        cells[y, x] = 0
    return Grid(cells)
