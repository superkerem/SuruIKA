import math
from dataclasses import dataclass

from swarm_common.types import Formation, Pose2D


@dataclass(frozen=True)
class FormationSettings:
    distance: float
    angle_deg: float
    column_corridor_width: float
    column_release_width: float
    column_hold_time: float
    corridor_margin: float
    adaptive_corridor_width: bool


def slot_parameters(index, formation, settings):
    if formation is Formation.COLUMN:
        return (index + 1) * settings.distance, math.pi
    row = index // 2 + 1
    side = 1.0 if index % 2 == 0 else -1.0
    return row * settings.distance, math.pi + side * math.radians(settings.angle_deg)


def slot_pose(leader, length, bearing):
    return Pose2D(
        leader.x + length * math.cos(leader.yaw + bearing),
        leader.y + length * math.sin(leader.yaw + bearing),
        leader.yaw,
    )


def formation_width(follower_count, settings):
    rows = (follower_count + 1) // 2
    return 2.0 * rows * settings.distance * math.sin(math.radians(settings.angle_deg))


def assign_slots(leader, followers, formation, settings):
    waiting = {member.robot_id: member.pose for member in followers}
    order = []
    for index in range(len(followers)):
        slot = slot_pose(leader, *slot_parameters(index, formation, settings))
        nearest = min(
            waiting, key=lambda i: (math.dist(waiting[i].point, slot.point), i)
        )
        order.append(nearest)
        del waiting[nearest]
    return order


def close_gaps(order, active_ids):
    kept = [robot_id for robot_id in order if robot_id in active_ids]
    return kept + sorted(set(active_ids) - set(kept))


def corridor_width(readings):
    left = [r.distance * math.sin(r.angle) for r in readings if r.angle > 0.0]
    right = [-r.distance * math.sin(r.angle) for r in readings if r.angle < 0.0]
    return min(left, default=math.inf) + min(right, default=math.inf)


def formation_lag(leader, follower_poses, formation, settings):
    distances = [
        math.dist(pose.point, slot_pose(leader, *slot_parameters(i, formation, settings)).point)
        for i, pose in enumerate(follower_poses)
        if pose is not None
    ]
    return max(distances, default=0.0)


class FormationSelector:
    def __init__(self, settings):
        self._settings = settings
        self._pending_since = None
        self.formation = Formation.V

    def reset(self):
        self._pending_since = None
        self.formation = Formation.V

    def update(self, width, follower_count, now):
        enter, leave = self._limits(follower_count)
        in_column = self.formation is Formation.COLUMN
        wants_change = width >= leave if in_column else width < enter
        if not wants_change or follower_count == 0:
            self._pending_since = None
            return False
        if in_column:
            if self._pending_since is None:
                self._pending_since = now
            if now - self._pending_since < self._settings.column_hold_time:
                return False
        self.formation = Formation.V if in_column else Formation.COLUMN
        self._pending_since = None
        return True

    def _limits(self, follower_count):
        enter = self._settings.column_corridor_width
        hysteresis = self._settings.column_release_width - enter
        if self._settings.adaptive_corridor_width:
            needed = formation_width(follower_count, self._settings)
            enter = max(enter, needed + self._settings.corridor_margin)
        return enter, enter + hysteresis
