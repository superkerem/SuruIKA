from dataclasses import dataclass

from swarm_common.types import EventKind, MissionPhase

ACTIVE_PHASES = frozenset(
    {
        MissionPhase.LEADER_ELECTION,
        MissionPhase.NAVIGATING,
        MissionPhase.REPLANNING,
        MissionPhase.FINAL_APPROACH,
    }
)
FINISHED_PHASES = frozenset({MissionPhase.COMPLETED, MissionPhase.INACTIVE})


@dataclass(frozen=True)
class MissionLimits:
    ground_silence: float
    battery_low: float
    stall_time: float
    approach_timeout: float


@dataclass(frozen=True)
class Observation:
    now: float
    mission_id: int | None = None
    leader_known: bool = False
    planning_active: bool = False
    distance_to_target: float = float('inf')
    approach_distance: float = 0.0
    line_of_sight: bool = False
    arrival_contact: bool = False
    stop_requested: bool = False
    ground_silence: float = 0.0
    battery: float = 1.0
    stall_time: float = 0.0


class MissionStateMachine:
    def __init__(self, limits):
        self._limits = limits
        self._mission_id = None
        self._phase_since = 0.0
        self._resume_phase = MissionPhase.IDLE
        self.phase = MissionPhase.IDLE

    def step(self, seen):
        events = []
        if self._must_stop(seen):
            if self.phase is not MissionPhase.EMERGENCY_STOP:
                self._resume_phase = self._phase_after_stop()
                self._enter(MissionPhase.EMERGENCY_STOP, seen.now)
                events.append(EventKind.EMERGENCY_STOP_ENGAGED)
            return events
        if self.phase is MissionPhase.EMERGENCY_STOP:
            self._enter(self._resume_phase, seen.now)
            events.append(EventKind.EMERGENCY_STOP_RELEASED)
        self._accept_mission(seen)
        if self.phase in ACTIVE_PHASES and self._is_unfit(seen):
            self._enter(MissionPhase.INACTIVE, seen.now)
            return [*events, EventKind.ROBOT_INACTIVE]
        return events + self._advance(seen)

    def _must_stop(self, seen):
        engaged = seen.mission_id is not None or self.phase is not MissionPhase.IDLE
        silent = engaged and seen.ground_silence > self._limits.ground_silence
        return seen.stop_requested or silent

    def _phase_after_stop(self):
        if self.phase in ACTIVE_PHASES:
            return MissionPhase.LEADER_ELECTION
        return self.phase

    def _accept_mission(self, seen):
        if seen.mission_id is not None and seen.mission_id != self._mission_id:
            self._mission_id = seen.mission_id
            self._enter(MissionPhase.LEADER_ELECTION, seen.now)

    def _is_unfit(self, seen):
        exhausted = seen.battery < self._limits.battery_low
        return exhausted or seen.stall_time >= self._limits.stall_time

    def _advance(self, seen):
        handler = {
            MissionPhase.LEADER_ELECTION: self._during_election,
            MissionPhase.NAVIGATING: self._during_navigation,
            MissionPhase.REPLANNING: self._during_replanning,
            MissionPhase.FINAL_APPROACH: self._during_approach,
        }.get(self.phase)
        return handler(seen) if handler else []

    def _during_election(self, seen):
        if seen.leader_known:
            self._enter(MissionPhase.NAVIGATING, seen.now)
        return []

    def _during_navigation(self, seen):
        if seen.distance_to_target <= seen.approach_distance and seen.line_of_sight:
            self._enter(MissionPhase.FINAL_APPROACH, seen.now)
        elif not seen.leader_known:
            self._enter(MissionPhase.LEADER_ELECTION, seen.now)
        elif seen.planning_active:
            self._enter(MissionPhase.REPLANNING, seen.now)
        return []

    def _during_replanning(self, seen):
        if not seen.leader_known:
            self._enter(MissionPhase.LEADER_ELECTION, seen.now)
        elif not seen.planning_active:
            self._enter(MissionPhase.NAVIGATING, seen.now)
        return []

    def _during_approach(self, seen):
        if seen.arrival_contact:
            self._enter(MissionPhase.COMPLETED, seen.now)
            return [EventKind.ARRIVAL_CONFIRMED]
        if seen.now - self._phase_since > self._limits.approach_timeout:
            self._enter(MissionPhase.NAVIGATING, seen.now)
        return []

    def _enter(self, phase, now):
        self.phase = phase
        self._phase_since = now
