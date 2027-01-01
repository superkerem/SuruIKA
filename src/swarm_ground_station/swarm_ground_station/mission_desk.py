import math
from dataclasses import dataclass
from enum import Enum, auto

from swarm_common.types import MissionPhase

FINISHED_PHASES = frozenset({MissionPhase.COMPLETED, MissionPhase.INACTIVE})
ALGORITHMS = ('astar', 'dstar_lite')


class DeskState(Enum):
    READY = auto()
    RUNNING = auto()
    STOPPING_FOR_RESET = auto()
    CLEARING = auto()


class DeskCommand(Enum):
    ENGAGE_STOP = auto()
    RELEASE_STOP = auto()
    RESET_ROBOTS = auto()


@dataclass(frozen=True)
class DeskSettings:
    heartbeat_timeout: float
    settle_time: float
    station_tolerance: float
    arena_size: float
    team_size: int
    station: tuple


@dataclass(frozen=True)
class RobotReport:
    robot_id: int
    phase: MissionPhase
    leader_id: int
    epoch: int


@dataclass(frozen=True)
class Reply:
    accepted: bool
    message: str


@dataclass(frozen=True)
class MissionSummary:
    phase: MissionPhase
    leader_id: int
    epoch: int
    total: int
    completed: int
    inactive: int

    @property
    def remaining(self):
        return self.total - self.completed - self.inactive


class MissionDesk:
    def __init__(self, settings):
        self._settings = settings
        self._reports = {}
        self._last_seen = {}
        self._deadline = 0.0
        self.state = DeskState.READY
        self.stop_engaged = False

    def on_report(self, report, now):
        self._reports[report.robot_id] = report
        self._last_seen[report.robot_id] = now

    def request_start(self, target, algorithm, now):
        refusal = self._refusal(target, algorithm, now)
        if refusal:
            return Reply(False, refusal)
        self.state = DeskState.RUNNING
        if math.dist(target, self._settings.station) > self._settings.station_tolerance:
            return Reply(True, 'Görev başladı. Uyarı: hedefte pano yok, varış onayı gelmez.')
        return Reply(True, 'Görev başladı.')

    def request_stop(self, engaged):
        if self._is_resetting():
            return Reply(False, 'Sıfırlama sürüyor.'), []
        self.stop_engaged = engaged
        command = DeskCommand.ENGAGE_STOP if engaged else DeskCommand.RELEASE_STOP
        message = 'Acil durdurma etkin.' if engaged else 'Robotlar devam ediyor.'
        return Reply(True, message), [command]

    def request_reset(self, now):
        if self._is_resetting():
            return Reply(False, 'Sıfırlama zaten sürüyor.'), []
        self.state = DeskState.STOPPING_FOR_RESET
        self.stop_engaged = True
        self._deadline = now + self._settings.settle_time
        return Reply(True, 'Sıfırlanıyor.'), [DeskCommand.ENGAGE_STOP]

    def tick(self, now):
        if not self._is_resetting() or now < self._deadline:
            return []
        if self.state is DeskState.STOPPING_FOR_RESET:
            self.state = DeskState.CLEARING
            self._deadline = now + self._settings.settle_time
            self._reports.clear()
            self._last_seen.clear()
            return [DeskCommand.RESET_ROBOTS]
        self.state = DeskState.READY
        self.stop_engaged = False
        return [DeskCommand.RELEASE_STOP]

    def is_team_ready(self, now):
        ready = [r for r in self._alive(now) if r.phase is MissionPhase.IDLE]
        return len(ready) >= max(self._settings.team_size, 1)

    def summary(self, now):
        alive = self._alive(now)
        completed = sum(r.phase is MissionPhase.COMPLETED for r in self._reports.values())
        inactive = sum(
            r.phase is not MissionPhase.COMPLETED
            and (r.phase is MissionPhase.INACTIVE or r not in alive)
            for r in self._reports.values()
        )
        newest = max(alive, key=lambda r: (r.epoch, r.leader_id), default=None)
        return MissionSummary(
            phase=self._overall_phase(alive, completed, newest),
            leader_id=newest.leader_id if newest else 0,
            epoch=newest.epoch if newest else 0,
            total=len(self._reports),
            completed=completed,
            inactive=inactive,
        )

    def _refusal(self, target, algorithm, now):
        alive = self._alive(now)
        half_size = self._settings.arena_size / 2.0
        if self._is_resetting():
            return 'Sıfırlama sürüyor.'
        if self.stop_engaged:
            return 'Önce acil durdurmayı kaldırın.'
        if algorithm not in ALGORITHMS:
            return f'Bilinmeyen algoritma: {algorithm}'
        if not all(math.isfinite(v) and abs(v) < half_size for v in target):
            return 'Hedef sahanın dışında.'
        if any(r.phase is not MissionPhase.IDLE for r in alive):
            return 'Robotlar görevde. Önce sıfırlayın.'
        if not self.is_team_ready(now):
            return f'Hazır robot: {len(alive)}/{max(self._settings.team_size, 1)}'
        return ''

    def _overall_phase(self, alive, completed, newest):
        phases = {report.phase for report in alive}
        if self.stop_engaged or MissionPhase.EMERGENCY_STOP in phases:
            return MissionPhase.EMERGENCY_STOP
        working = [r for r in alive if r.phase not in FINISHED_PHASES]
        if not working and self._reports:
            return MissionPhase.COMPLETED if completed else MissionPhase.INACTIVE
        if phases <= {MissionPhase.IDLE}:
            return MissionPhase.IDLE
        leader = next((r for r in working if r.robot_id == newest.leader_id), None)
        return leader.phase if leader else max(r.phase for r in working)

    def _alive(self, now):
        timeout = self._settings.heartbeat_timeout
        return [r for i, r in self._reports.items() if now - self._last_seen[i] <= timeout]

    def _is_resetting(self):
        return self.state in (DeskState.STOPPING_FOR_RESET, DeskState.CLEARING)
