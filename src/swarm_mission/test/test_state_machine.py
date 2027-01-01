import pytest
from swarm_common.types import EventKind, MissionPhase

from swarm_mission.state_machine import MissionLimits, MissionStateMachine, Observation

LIMITS = MissionLimits(
    ground_silence=5.0, battery_low=0.2, stall_time=10.0, approach_timeout=20.0
)
MOVING = {'mission_id': 1, 'leader_known': True, 'approach_distance': 2.0}
NEAR = {**MOVING, 'distance_to_target': 1.9, 'line_of_sight': True}


def machine_in(phase):
    machine = MissionStateMachine(LIMITS)
    if phase is MissionPhase.IDLE:
        return machine
    machine.step(Observation(now=0.0, mission_id=1))
    if phase is MissionPhase.LEADER_ELECTION:
        return machine
    machine.step(Observation(now=0.1, **MOVING))
    if phase is MissionPhase.REPLANNING:
        machine.step(Observation(now=0.2, planning_active=True, **MOVING))
    if phase in (MissionPhase.FINAL_APPROACH, MissionPhase.COMPLETED):
        machine.step(Observation(now=0.2, **NEAR))
    if phase is MissionPhase.COMPLETED:
        machine.step(Observation(now=0.3, arrival_contact=True, **NEAR))
    if phase is MissionPhase.INACTIVE:
        machine.step(Observation(now=0.2, stall_time=10.0, **MOVING))
    assert machine.phase is phase
    return machine


def test_waits_without_target():
    machine = machine_in(MissionPhase.IDLE)
    machine.step(Observation(now=100.0, ground_silence=100.0))
    assert machine.phase is MissionPhase.IDLE


def test_target_starts_election_and_leader_starts_navigation():
    machine = machine_in(MissionPhase.IDLE)
    machine.step(Observation(now=0.0, mission_id=1))
    assert machine.phase is MissionPhase.LEADER_ELECTION
    machine.step(Observation(now=0.1, **MOVING))
    assert machine.phase is MissionPhase.NAVIGATING


def test_lost_leader_returns_to_election():
    for phase in (MissionPhase.NAVIGATING, MissionPhase.REPLANNING):
        machine = machine_in(phase)
        machine.step(Observation(now=1.0, mission_id=1, leader_known=False))
        assert machine.phase is MissionPhase.LEADER_ELECTION


def test_replanning_lasts_until_route_is_ready():
    machine = machine_in(MissionPhase.REPLANNING)
    machine.step(Observation(now=1.0, planning_active=True, **MOVING))
    assert machine.phase is MissionPhase.REPLANNING
    machine.step(Observation(now=1.1, **MOVING))
    assert machine.phase is MissionPhase.NAVIGATING


@pytest.mark.parametrize(
    ('distance', 'visible', 'expected'),
    [
        (2.0, True, MissionPhase.FINAL_APPROACH),
        (2.1, True, MissionPhase.NAVIGATING),
        (1.5, False, MissionPhase.NAVIGATING),
    ],
)
def test_approach_needs_distance_and_line_of_sight(distance, visible, expected):
    machine = machine_in(MissionPhase.NAVIGATING)
    seen = Observation(now=1.0, distance_to_target=distance, line_of_sight=visible, **MOVING)
    machine.step(seen)
    assert machine.phase is expected


def test_contact_completes_the_mission():
    machine = machine_in(MissionPhase.FINAL_APPROACH)
    events = machine.step(Observation(now=5.0, arrival_contact=True, **NEAR))
    assert machine.phase is MissionPhase.COMPLETED
    assert events == [EventKind.ARRIVAL_CONFIRMED]


def test_contact_outside_approach_is_ignored():
    machine = machine_in(MissionPhase.NAVIGATING)
    machine.step(Observation(now=1.0, arrival_contact=True, **MOVING))
    assert machine.phase is MissionPhase.NAVIGATING


def test_approach_times_out_after_twenty_seconds():
    machine = machine_in(MissionPhase.FINAL_APPROACH)
    machine.step(Observation(now=20.1, **NEAR))
    assert machine.phase is MissionPhase.FINAL_APPROACH
    machine.step(Observation(now=20.3, **NEAR))
    assert machine.phase is MissionPhase.NAVIGATING


def test_approach_continues_without_leader():
    machine = machine_in(MissionPhase.FINAL_APPROACH)
    machine.step(Observation(now=1.0, **{**NEAR, 'leader_known': False}))
    assert machine.phase is MissionPhase.FINAL_APPROACH


@pytest.mark.parametrize('phase', [p for p in MissionPhase if p is not MissionPhase.EMERGENCY_STOP])
def test_operator_stop_works_in_every_phase(phase):
    machine = machine_in(phase)
    events = machine.step(Observation(now=1.0, stop_requested=True, **MOVING))
    assert machine.phase is MissionPhase.EMERGENCY_STOP
    assert events == [EventKind.EMERGENCY_STOP_ENGAGED]
    assert machine.step(Observation(now=2.0, stop_requested=True, **MOVING)) == []


def test_silent_ground_station_stops_after_five_seconds():
    machine = machine_in(MissionPhase.NAVIGATING)
    machine.step(Observation(now=1.0, ground_silence=5.0, **MOVING))
    assert machine.phase is MissionPhase.NAVIGATING
    machine.step(Observation(now=1.1, ground_silence=5.1, **MOVING))
    assert machine.phase is MissionPhase.EMERGENCY_STOP


@pytest.mark.parametrize(
    ('phase', 'resumed'),
    [
        (MissionPhase.FINAL_APPROACH, MissionPhase.LEADER_ELECTION),
        (MissionPhase.COMPLETED, MissionPhase.COMPLETED),
        (MissionPhase.INACTIVE, MissionPhase.INACTIVE),
    ],
)
def test_release_resumes_unfinished_robots_only(phase, resumed):
    machine = machine_in(phase)
    waiting = {'mission_id': 1, 'leader_known': False}
    machine.step(Observation(now=1.0, stop_requested=True, **waiting))
    events = machine.step(Observation(now=2.0, **waiting))
    assert events == [EventKind.EMERGENCY_STOP_RELEASED]
    assert machine.phase is resumed


@pytest.mark.parametrize('reason', [{'battery': 0.19}, {'stall_time': 10.0}])
def test_unfit_robot_becomes_inactive(reason):
    for phase in (
        MissionPhase.LEADER_ELECTION,
        MissionPhase.NAVIGATING,
        MissionPhase.REPLANNING,
        MissionPhase.FINAL_APPROACH,
    ):
        machine = machine_in(phase)
        events = machine.step(Observation(now=1.0, **MOVING, **reason))
        assert machine.phase is MissionPhase.INACTIVE
        assert events == [EventKind.ROBOT_INACTIVE]


def test_new_mission_restarts_finished_robot():
    machine = machine_in(MissionPhase.COMPLETED)
    machine.step(Observation(now=9.0, mission_id=2))
    assert machine.phase is MissionPhase.LEADER_ELECTION
