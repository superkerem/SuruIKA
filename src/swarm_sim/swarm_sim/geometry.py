import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Box:
    x: float
    y: float
    length: float
    width: float
    yaw: float = 0.0

    @property
    def area(self):
        return self.length * self.width

    @property
    def reach(self):
        return math.hypot(self.length, self.width) / 2.0

    @property
    def axes(self):
        cosine, sine = math.cos(self.yaw), math.sin(self.yaw)
        return (cosine, sine), (-sine, cosine)

    def corners(self):
        (ax, ay), (bx, by) = self.axes
        half_length, half_width = self.length / 2.0, self.width / 2.0
        return [
            (
                self.x + s * half_length * ax + t * half_width * bx,
                self.y + s * half_length * ay + t * half_width * by,
            )
            for s, t in ((1, 1), (-1, 1), (-1, -1), (1, -1))
        ]

    def grown(self, margin):
        return Box(self.x, self.y, self.length + 2 * margin, self.width + 2 * margin, self.yaw)

    def distance_to(self, x, y):
        (ax, ay), (bx, by) = self.axes
        dx, dy = x - self.x, y - self.y
        outside_length = max(abs(dx * ax + dy * ay) - self.length / 2.0, 0.0)
        outside_width = max(abs(dx * bx + dy * by) - self.width / 2.0, 0.0)
        return math.hypot(outside_length, outside_width)

    def overlaps(self, other):
        if math.hypot(self.x - other.x, self.y - other.y) > self.reach + other.reach:
            return False
        own_corners, other_corners = self.corners(), other.corners()
        for ax, ay in (*self.axes, *other.axes):
            own = [x * ax + y * ay for x, y in own_corners]
            theirs = [x * ax + y * ay for x, y in other_corners]
            if max(own) <= min(theirs) or max(theirs) <= min(own):
                return False
        return True

    def inside_square(self, half_size):
        return all(abs(x) <= half_size and abs(y) <= half_size for x, y in self.corners())
