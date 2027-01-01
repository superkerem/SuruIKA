import math
from dataclasses import dataclass

ROUNDING_GUARD = 1e-9


@dataclass(frozen=True)
class GridIndexer:
    resolution: float

    def cell_of(self, x, y):
        return (
            math.floor(x / self.resolution + ROUNDING_GUARD),
            math.floor(y / self.resolution + ROUNDING_GUARD),
        )

    def centre_of(self, cell):
        return (cell[0] + 0.5) * self.resolution, (cell[1] + 0.5) * self.resolution

    def disk_offsets(self, radius):
        reach = math.ceil(radius / self.resolution)
        limit = (radius / self.resolution) ** 2 + ROUNDING_GUARD
        span = range(-reach, reach + 1)
        return [(dx, dy) for dx in span for dy in span if dx * dx + dy * dy <= limit]

    def cells_along(self, start, end):
        cell, last = self.cell_of(*start), self.cell_of(*end)
        cells = [cell]
        dx, dy = end[0] - start[0], end[1] - start[1]
        step_x, step_y = (1 if dx > 0 else -1), (1 if dy > 0 else -1)
        cross_x = self._first_crossing(start[0], dx, cell[0], step_x)
        cross_y = self._first_crossing(start[1], dy, cell[1], step_y)
        delta_x = self.resolution / abs(dx) if dx else math.inf
        delta_y = self.resolution / abs(dy) if dy else math.inf
        remaining = abs(last[0] - cell[0]) + abs(last[1] - cell[1])
        for _ in range(remaining):
            if cross_x < cross_y:
                cell = cell[0] + step_x, cell[1]
                cross_x += delta_x
            else:
                cell = cell[0], cell[1] + step_y
                cross_y += delta_y
            cells.append(cell)
        return cells

    def _first_crossing(self, origin, direction, index, step):
        if not direction:
            return math.inf
        boundary = (index + (1 if step > 0 else 0)) * self.resolution
        return (boundary - origin) / direction


class ObstacleField:
    def __init__(self, resolution, clearance):
        self._indexer = GridIndexer(resolution)
        self._offsets = self._indexer.disk_offsets(clearance)
        self._occupied = set()
        self._blocked = set()

    def clear(self):
        self._occupied.clear()
        self._blocked.clear()

    def add(self, cells):
        for cell in cells:
            if cell in self._occupied:
                continue
            self._occupied.add(cell)
            self._blocked.update((cell[0] + dx, cell[1] + dy) for dx, dy in self._offsets)

    def nearest_occupied(self, point, radius):
        column, row = self._indexer.cell_of(*point)
        reach = math.ceil(radius / self._indexer.resolution)
        nearby = [
            self._indexer.centre_of((x, y))
            for x in range(column - reach, column + reach + 1)
            for y in range(row - reach, row + reach + 1)
            if (x, y) in self._occupied
        ]
        return [centre for centre in nearby if math.dist(centre, point) <= radius]

    def is_free(self, point):
        return self._indexer.cell_of(*point) not in self._blocked

    def is_segment_free(self, start, end):
        cells = self._indexer.cells_along(start, end)
        return self._blocked.isdisjoint(cells)
