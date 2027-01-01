from dataclasses import dataclass
from enum import IntEnum


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float = 0.0

    @property
    def point(self):
        return self.x, self.y


class MissionPhase(IntEnum):
    IDLE = 0
    LEADER_ELECTION = 1
    NAVIGATING = 2
    REPLANNING = 3
    FINAL_APPROACH = 4
    COMPLETED = 5
    EMERGENCY_STOP = 6
    INACTIVE = 7


class EventKind(IntEnum):
    LEADER_LOST = 0
    LEADER_ELECTED = 1
    PATH_PLANNED = 2
    REPLANNED = 3
    PLANNING_FAILED = 4
    ARRIVAL_CONFIRMED = 5
    NODE_FAILED = 6
    NODE_EXITED = 7
    ROBOT_INACTIVE = 8
    EMERGENCY_STOP_ENGAGED = 9
    EMERGENCY_STOP_RELEASED = 10
    LOCAL_MINIMUM = 11
    COLLISION = 12
    FORMATION_CHANGED = 13


class ReplanTrigger(IntEnum):
    NONE = 0
    NEW_OBSTACLE = 1
    PATH_DEVIATION = 2
    NEW_LEADER = 3
    LOCAL_MINIMUM = 4


class Formation(IntEnum):
    V = 0
    COLUMN = 1


class LeadershipTracker:
    def __init__(self):
        self.leader_id = 0
        self.epoch = 0
        self.score = 0.0
        self.since = 0.0

    def announce(self, leader_id, epoch, score, stamp):
        same = (leader_id, epoch) == (self.leader_id, self.epoch)
        newer = epoch > self.epoch
        stronger = epoch == self.epoch and (score, leader_id) > (self.score, self.leader_id)
        if same or not (newer or stronger):
            return False
        self.leader_id, self.epoch, self.score, self.since = leader_id, epoch, score, stamp
        return True

    def clear(self):
        self.leader_id = 0
