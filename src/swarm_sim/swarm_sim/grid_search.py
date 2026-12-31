import heapq
import math

DIAGONAL = math.sqrt(2.0)
NEIGHBOURS = [
    (1, 0, 1.0),
    (-1, 0, 1.0),
    (0, 1, 1.0),
    (0, -1, 1.0),
    (1, 1, DIAGONAL),
    (1, -1, DIAGONAL),
    (-1, 1, DIAGONAL),
    (-1, -1, DIAGONAL),
]


class OccupancyGrid:
    def __init__(self, arena_size, resolution):
        self.resolution = resolution
        self.half_size = arena_size / 2.0
        self.count = round(arena_size / resolution)
        self.blocked = bytearray(self.count * self.count)

    def cell_of(self, x, y):
        column = math.floor((x + self.half_size) / self.resolution)
        row = math.floor((y + self.half_size) / self.resolution)
        return min(max(column, 0), self.count - 1), min(max(row, 0), self.count - 1)

    def centre_of(self, cell):
        return (
            (cell[0] + 0.5) * self.resolution - self.half_size,
            (cell[1] + 0.5) * self.resolution - self.half_size,
        )

    def is_free(self, column, row):
        inside = 0 <= column < self.count and 0 <= row < self.count
        return inside and not self.blocked[row * self.count + column]

    def block_border(self, margin):
        for row in range(self.count):
            for column in range(self.count):
                x, y = self.centre_of((column, row))
                if max(abs(x), abs(y)) > self.half_size - margin:
                    self.blocked[row * self.count + column] = 1

    def block_box(self, box, margin):
        reach = box.reach + margin
        first_column, first_row = self.cell_of(box.x - reach, box.y - reach)
        last_column, last_row = self.cell_of(box.x + reach, box.y + reach)
        for row in range(first_row, last_row + 1):
            for column in range(first_column, last_column + 1):
                x, y = self.centre_of((column, row))
                if box.distance_to(x, y) <= margin:
                    self.blocked[row * self.count + column] = 1


def octile_distance(first, second):
    dx, dy = abs(first[0] - second[0]), abs(first[1] - second[1])
    return max(dx, dy) + (DIAGONAL - 1.0) * min(dx, dy)


def find_path_length(grid, start, goal):
    start_cell, goal_cell = grid.cell_of(*start), grid.cell_of(*goal)
    if not grid.is_free(*start_cell) or not grid.is_free(*goal_cell):
        return None

    costs = {start_cell: 0.0}
    closed = set()
    queue = [(octile_distance(start_cell, goal_cell), start_cell)]
    while queue:
        _, cell = heapq.heappop(queue)
        if cell == goal_cell:
            return costs[cell] * grid.resolution
        if cell in closed:
            continue
        closed.add(cell)
        column, row = cell
        for dx, dy, step in NEIGHBOURS:
            if not grid.is_free(column + dx, row + dy):
                continue
            if dx and dy and not (grid.is_free(column + dx, row) and grid.is_free(column, row + dy)):
                continue
            neighbour = (column + dx, row + dy)
            cost = costs[cell] + step
            if cost < costs.get(neighbour, math.inf):
                costs[neighbour] = cost
                heapq.heappush(queue, (cost + octile_distance(neighbour, goal_cell), neighbour))
    return None
