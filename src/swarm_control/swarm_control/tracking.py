import math
from dataclasses import dataclass

from swarm_common.angles import to_body_frame, wrap_angle

from swarm_control.motion import STOPPED, Velocity


@dataclass(frozen=True)
class TrackingGains:
    lookahead_distance: float
    turn_in_place_angle: float
    heading_gain: float
    follow_linear_gain: float
    follow_angular_gain: float
    position_tolerance: float


def closest_progress(path, point):
    best = (math.inf, 0, 0.0)
    for index, (start, end) in enumerate(zip(path, path[1:], strict=False)):
        dx, dy = end[0] - start[0], end[1] - start[1]
        squared = dx * dx + dy * dy
        projection = (point[0] - start[0]) * dx + (point[1] - start[1]) * dy
        ratio = min(max(projection / squared, 0.0), 1.0) if squared else 0.0
        nearest = start[0] + ratio * dx, start[1] + ratio * dy
        best = min(best, (math.dist(point, nearest), index, ratio))
    return best[1], best[2]


def lookahead_point(path, point, lookahead):
    if len(path) < 2:
        return path[-1]
    index, ratio = closest_progress(path, point)
    start, end = path[index], path[index + 1]
    current = (
        start[0] + ratio * (end[0] - start[0]),
        start[1] + ratio * (end[1] - start[1]),
    )
    remaining = lookahead
    for following in path[index + 1:]:
        length = math.dist(current, following)
        if length >= remaining:
            share = remaining / length if length else 0.0
            return (
                current[0] + share * (following[0] - current[0]),
                current[1] + share * (following[1] - current[1]),
            )
        remaining -= length
        current = following
    return path[-1]


class PurePursuit:
    def __init__(self, gains):
        self._gains = gains

    def command(self, pose, path, speed, lookahead=None):
        lookahead = lookahead or self._gains.lookahead_distance
        target = lookahead_point(path, pose.point, lookahead)
        x, y = to_body_frame(pose, target)
        distance = math.hypot(x, y)
        if distance <= self._gains.position_tolerance:
            return STOPPED
        heading_error = math.atan2(y, x)
        if abs(heading_error) > self._gains.turn_in_place_angle:
            return Velocity(0.0, self._gains.heading_gain * heading_error)
        reach = max(distance, lookahead)
        return Velocity(speed, speed * 2.0 * math.sin(heading_error) / reach)


class FormationFollower:
    def __init__(self, gains):
        self._gains = gains

    def command(self, pose, target, max_speed):
        x, y = to_body_frame(pose, target.point)
        distance = math.hypot(x, y)
        if distance <= self._gains.position_tolerance:
            alignment = wrap_angle(target.yaw - pose.yaw)
            return Velocity(0.0, self._gains.heading_gain * alignment)
        heading_error = math.atan2(y, x)
        angular = self._gains.follow_angular_gain * heading_error
        if abs(heading_error) > self._gains.turn_in_place_angle:
            return Velocity(0.0, angular)
        linear = min(self._gains.follow_linear_gain * distance, max_speed)
        return Velocity(linear * math.cos(heading_error), angular)
