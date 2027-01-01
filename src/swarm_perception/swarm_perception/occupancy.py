import math
from dataclasses import dataclass

from swarm_common.grid import GridIndexer


def log_odds(probability):
    return math.log(probability / (1.0 - probability))


@dataclass(frozen=True)
class MapSettings:
    hit_probability: float
    miss_probability: float
    occupied_probability: float
    min_probability: float
    max_probability: float
    max_range: float
    peer_mask_radius: float


@dataclass(frozen=True)
class RangeReading:
    angle: float
    distance: float


class LogOddsMap:
    def __init__(self, resolution, arena_size, settings):
        self._indexer = GridIndexer(resolution)
        self._half_size = arena_size / 2.0
        self._settings = settings
        self._hit = log_odds(settings.hit_probability)
        self._miss = log_odds(settings.miss_probability)
        self._threshold = log_odds(settings.occupied_probability)
        self._floor = log_odds(settings.min_probability)
        self._ceiling = log_odds(settings.max_probability)
        self._values = {}
        self._occupied = set()

    @property
    def occupied(self):
        return frozenset(self._occupied)

    def value(self, cell):
        return self._values.get(cell, 0.0)

    def update_cell(self, cell, increment):
        value = self.value(cell) + increment
        self._values[cell] = min(max(value, self._floor), self._ceiling)

    def integrate_scan(self, pose, sensor_offset, readings, peers=()):
        origin = (
            pose.x + sensor_offset * math.cos(pose.yaw),
            pose.y + sensor_offset * math.sin(pose.yaw),
        )
        hits, misses = set(), set()
        for reading in readings:
            self._trace(origin, pose.yaw + reading.angle, reading.distance, peers, hits, misses)
        for cell in misses - hits:
            self.update_cell(cell, self._miss)
        for cell in hits:
            self.update_cell(cell, self._hit)
        return self._newly_occupied(hits)

    def merge(self, cells):
        for cell, value in cells.items():
            limited = min(max(value, self._floor), self._ceiling)
            self._values[cell] = max(self.value(cell), limited)
        return self._newly_occupied(cells)

    def _trace(self, origin, direction, distance, peers, hits, misses):
        echo = math.isfinite(distance) and distance <= self._settings.max_range
        length = distance if echo else self._settings.max_range
        end = origin[0] + length * math.cos(direction), origin[1] + length * math.sin(direction)
        cells = self._indexer.cells_along(origin, end)
        misses.update(cells[:-1])
        if echo and self._belongs_to_arena(end) and not self._is_peer(end, peers):
            hits.add(cells[-1])

    def _belongs_to_arena(self, point):
        return max(abs(point[0]), abs(point[1])) < self._half_size

    def _is_peer(self, point, peers):
        radius = self._settings.peer_mask_radius
        return any(math.hypot(point[0] - p.x, point[1] - p.y) <= radius for p in peers)

    def _newly_occupied(self, cells):
        fresh = {
            cell: self._values[cell]
            for cell in cells
            if cell not in self._occupied and self._values[cell] >= self._threshold
        }
        self._occupied.update(fresh)
        return fresh
