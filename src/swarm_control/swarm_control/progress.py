import math


class ProgressMonitor:
    def __init__(self, radius):
        self._radius = radius
        self._anchor = None
        self._since = 0.0

    def update(self, position, wants_to_move, now):
        moved = self._anchor is None or math.dist(position, self._anchor) >= self._radius
        if moved or not wants_to_move:
            self._anchor = position
            self._since = now
        return now - self._since


def cells_ahead(indexer, pose, distance, half_width):
    step = indexer.resolution / 2.0
    count = math.ceil(half_width / step)
    cosine, sine = math.cos(pose.yaw), math.sin(pose.yaw)
    return sorted(
        {
            indexer.cell_of(
                pose.x + cosine * distance - sine * offset * step,
                pose.y + sine * distance + cosine * offset * step,
            )
            for offset in range(-count, count + 1)
        }
    )
