import math
from dataclasses import dataclass

from swarm_common.angles import to_body_frame
from swarm_common.types import Pose2D


@dataclass(frozen=True)
class GuidanceSettings:
    trail_spacing: float
    trail_lookahead: float
    trail_view_distance: float
    yield_distance: float
    yield_angle: float
    passing_offset: float


class LeaderTrail:
    def __init__(self, spacing):
        self._spacing = spacing
        self.points = []

    def record(self, point):
        if not self.points or math.dist(self.points[-1], point) >= self._spacing:
            self.points.append(point)

    def point_behind(self, distance):
        travelled = 0.0
        for index in range(len(self.points) - 1, 0, -1):
            travelled += math.dist(self.points[index], self.points[index - 1])
            if travelled >= distance:
                return index - 1
        return 0


class FollowerGuidance:
    def __init__(self, settings, obstacles):
        self._settings = settings
        self._obstacles = obstacles

    def target(self, pose, leader, slot, trail, slot_distance):
        if self._must_yield(pose, leader):
            return self._retreat(pose, slot, trail)
        if self._obstacles.is_free(slot.point) and self._is_visible(pose, slot.point):
            return slot
        return self._along_trail(pose, slot, trail, slot_distance)

    def _must_yield(self, pose, leader):
        x, y = to_body_frame(leader, pose.point)
        settings = self._settings
        if math.hypot(x, y) > settings.yield_distance:
            return False
        if abs(math.atan2(y, x)) > settings.yield_angle:
            return False
        return not any(self._can_pass(leader, side) for side in (1.0, -1.0))

    def _can_pass(self, leader, side):
        offset = side * self._settings.passing_offset
        beside = (
            leader.x - offset * math.sin(leader.yaw),
            leader.y + offset * math.cos(leader.yaw),
        )
        return self._obstacles.is_segment_free(leader.point, beside)

    def _retreat(self, pose, slot, trail):
        points = trail.points
        if not points:
            return slot
        index = min(range(len(points)), key=lambda i: math.dist(points[i], pose.point))
        while index > 0:
            if math.dist(points[index], pose.point) >= self._settings.trail_lookahead:
                break
            index -= 1
        x, y = points[index]
        return Pose2D(x, y, math.atan2(y - pose.y, x - pose.x))

    def _is_visible(self, pose, point):
        return self._obstacles.is_segment_free(pose.point, point)

    def _along_trail(self, pose, slot, trail, slot_distance):
        if not trail.points:
            return slot
        last = trail.point_behind(slot_distance)
        points = trail.points[: last + 1]
        index = self._furthest_visible(pose, points)
        while index < last:
            if math.dist(points[index], pose.point) >= self._settings.trail_lookahead:
                break
            index += 1
        x, y = points[index]
        return Pose2D(x, y, math.atan2(y - pose.y, x - pose.x))

    def _furthest_visible(self, pose, points):
        reach = self._settings.trail_view_distance
        for index in range(len(points) - 1, -1, -1):
            near = math.dist(points[index], pose.point) <= reach
            if near and self._is_visible(pose, points[index]):
                return index
        return min(range(len(points)), key=lambda i: math.dist(points[i], pose.point))
