import math

from swarm_common.grid import GridIndexer

STRAIGHT_COST = 1000
DIAGONAL_COST = 1414


class PlanningGrid:
    def __init__(self, arena_size, resolution, inflation_radius):
        self._indexer = GridIndexer(resolution)
        self._half_count = round(arena_size / resolution / 2.0)
        self.resolution = resolution
        self.width = 2 * self._half_count + 2
        self.size = self.width * self.width
        self._counts = [0] * self.size
        self._occupied = set()
        self._virtual = set()
        self._offsets = [
            dy * self.width + dx for dx, dy in self._indexer.disk_offsets(inflation_radius)
        ]
        self.moves = self._build_moves()
        self._block_border(math.ceil(inflation_radius / resolution))

    def _build_moves(self):
        w = self.width
        straight = [(step, step, step, STRAIGHT_COST) for step in (1, -1, w, -w)]
        diagonal = [
            (horizontal + vertical, horizontal, vertical, DIAGONAL_COST)
            for horizontal in (1, -1)
            for vertical in (w, -w)
        ]
        return straight + diagonal

    def _block_border(self, margin):
        first, last = 1 + margin, self.width - 2 - margin
        for index in range(self.size):
            row, column = divmod(index, self.width)
            if not (first <= row <= last and first <= column <= last):
                self._counts[index] = 1

    def index_of(self, x, y):
        column, row = self._indexer.cell_of(x, y)
        return self._index_of_cell((column, row))

    def _index_of_cell(self, cell):
        limit = 2 * self._half_count - 1
        column = min(max(cell[0] + self._half_count, 0), limit) + 1
        row = min(max(cell[1] + self._half_count, 0), limit) + 1
        return row * self.width + column

    def _contains(self, cell):
        return -self._half_count <= min(cell) and max(cell) < self._half_count

    def point_of(self, index):
        row, column = divmod(index, self.width)
        cell = column - 1 - self._half_count, row - 1 - self._half_count
        return self._indexer.centre_of(cell)

    def is_free(self, index):
        return self._counts[index] == 0

    def can_move(self, index, horizontal, vertical, step):
        counts = self._counts
        return not (
            counts[index]
            or counts[index + step]
            or counts[index + horizontal]
            or counts[index + vertical]
        )

    def add_obstacles(self, cells, virtual=False):
        fresh = [c for c in cells if c not in self._occupied and self._contains(c)]
        changed = []
        for cell in fresh:
            self._occupied.add(cell)
            if virtual:
                self._virtual.add(cell)
            changed += self._shift_counts(cell, 1)
        if not virtual:
            self._virtual.difference_update(cells)
        return changed

    def clear_virtual_obstacles(self):
        changed = []
        for cell in self._virtual:
            self._occupied.discard(cell)
            changed += self._shift_counts(cell, -1)
        self._virtual.clear()
        return changed

    def _shift_counts(self, cell, amount):
        centre = self._index_of_cell(cell)
        changed = []
        for offset in self._offsets:
            index = centre + offset
            if not 0 <= index < self.size:
                continue
            before = self._counts[index]
            self._counts[index] = before + amount
            if (before == 0) != (self._counts[index] == 0):
                changed.append(index)
        return changed

    def nearest_free(self, index):
        if self.is_free(index):
            return index
        row, column = divmod(index, self.width)
        for radius in range(1, self.width):
            ring = [
                (row + dy, column + dx)
                for dx in range(-radius, radius + 1)
                for dy in range(-radius, radius + 1)
                if max(abs(dx), abs(dy)) == radius
            ]
            free = [
                (r - row) ** 2 + (c - column) ** 2 << 32 | (r * self.width + c)
                for r, c in ring
                if 0 <= r < self.width
                and 0 <= c < self.width
                and self.is_free(r * self.width + c)
            ]
            if free:
                return min(free) & 0xFFFFFFFF
        return None

    def heuristic(self, first, second):
        first_row, first_column = divmod(first, self.width)
        second_row, second_column = divmod(second, self.width)
        dx, dy = abs(first_column - second_column), abs(first_row - second_row)
        diagonal, straight = min(dx, dy), abs(dx - dy)
        return DIAGONAL_COST * diagonal + STRAIGHT_COST * straight
