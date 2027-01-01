from dataclasses import dataclass

from swarm_common.types import MissionPhase, Pose2D

CANDIDATE_PHASES = frozenset(
    {
        MissionPhase.IDLE,
        MissionPhase.LEADER_ELECTION,
        MissionPhase.NAVIGATING,
        MissionPhase.REPLANNING,
    }
)
FINISHED_PHASES = frozenset({MissionPhase.COMPLETED, MissionPhase.INACTIVE})


@dataclass(frozen=True)
class Member:
    robot_id: int
    pose: Pose2D
    battery: float
    phase: int
    score: float = 0.0
    epoch: int = 0

    @property
    def rank(self):
        return self.score, self.robot_id


class MembershipTable:
    def __init__(self, timeout):
        self._timeout = timeout
        self._members = {}
        self._last_seen = {}

    def clear(self):
        self._members.clear()
        self._last_seen.clear()

    def update(self, member, now):
        self._members[member.robot_id] = member
        self._last_seen[member.robot_id] = now

    def expect(self, robot_id, now):
        self._last_seen.setdefault(robot_id, now)

    def get(self, robot_id):
        return self._members.get(robot_id)

    def silence(self, robot_id, now):
        return now - self._last_seen[robot_id] if robot_id in self._last_seen else float('inf')

    def is_alive(self, robot_id, now):
        return self.silence(robot_id, now) <= self._timeout

    def alive(self, now):
        return [m for i, m in self._members.items() if self.is_alive(i, now)]

    def candidates(self, now):
        return [member for member in self.alive(now) if member.phase in CANDIDATE_PHASES]


def priority_score(battery, distance, max_distance, battery_weight, distance_weight):
    return battery_weight * battery - distance_weight * distance / max_distance
