import math
from dataclasses import dataclass

from swarm_control.motion import Velocity


@dataclass(frozen=True)
class PotentialFieldSettings:
    obstacle_range: float
    robot_range: float
    obstacle_gain: float
    robot_gain: float
    linear_coupling: float
    angular_coupling: float
    minimum_distance: float
    passing_bias: float
    priority_scale: float


def repulsion(distance, influence, gain):
    if distance > influence:
        return 0.0
    return gain * (1.0 / distance - 1.0 / influence) / distance**2


class PotentialField:
    def __init__(self, settings):
        self._settings = settings

    def force(self, readings, peers, range_scale=1.0):
        settings = self._settings
        obstacle_range = settings.obstacle_range * range_scale
        robot_range = settings.robot_range * range_scale
        total_x = total_y = 0.0
        for reading in readings:
            magnitude = self._magnitude(reading.distance, obstacle_range, settings.obstacle_gain)
            total_x -= magnitude * math.cos(reading.angle)
            total_y -= magnitude * math.sin(reading.angle)
        for x, y, gain_scale in peers:
            distance = math.hypot(x, y)
            magnitude = self._magnitude(distance, robot_range, gain_scale * settings.robot_gain)
            if distance > 0.0:
                bias = settings.passing_bias if x > 0.0 else 0.0
                total_x -= magnitude * (x - bias * y) / distance
                total_y -= magnitude * (y + bias * x) / distance
        return total_x, total_y

    def adjust(self, velocity, force):
        return Velocity(
            velocity.linear + self._settings.linear_coupling * force[0],
            velocity.angular + self._settings.angular_coupling * force[1],
        )

    def _magnitude(self, distance, influence, gain):
        return repulsion(max(distance, self._settings.minimum_distance), influence, gain)
