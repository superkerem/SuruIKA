import pytest
from swarm_common.types import MissionPhase
from swarm_ground_station.mission_desk import (
    DeskCommand,
    DeskSettings,
    DeskState,
    MissionDesk,
    RobotReport,
)

STATION = (8.95, 0.0)
SETTINGS = DeskSettings(
    heartbeat_timeout=2.0,
    settle_time=1.0,
    station_tolerance=0.5,
    arena_size=20.0,
    team_size=3,
    station=STATION,
)


def desk_with(*phases, now=0.0, leader_id=0, epoch=0):
    desk = MissionDesk(SETTINGS)
    report_all(desk, phases, now, leader_id, epoch)
    return desk


def report_all(desk, phases, now, leader_id=0, epoch=0):
    for robot_id, phase in enumerate(phases, start=1):
        desk.on_report(RobotReport(robot_id, phase, leader_id, epoch), now)


IDLE_TEAM = [MissionPhase.IDLE] * 3


def test_mission_starts_when_the_whole_team_is_ready():
    desk = desk_with(*IDLE_TEAM)
    assert desk.request_start(STATION, 'astar', 0.5).accepted
    assert desk.state is DeskState.RUNNING


def test_missing_robot_blocks_the_start():
    desk = desk_with(*IDLE_TEAM[:2])
    reply = desk.request_start(STATION, 'astar', 0.5)
    assert not reply.accepted
    assert '2/3' in reply.message


def test_silent_robot_is_not_ready():
    assert not desk_with(*IDLE_TEAM).request_start(STATION, 'astar', 2.5).accepted


@pytest.mark.parametrize(
    ('target', 'algorithm'),
    [((10.5, 0.0), 'astar'), ((float('nan'), 0.0), 'astar'), (STATION, 'rrt')],
)
def test_invalid_requests_are_refused(target, algorithm):
    assert not desk_with(*IDLE_TEAM).request_start(target, algorithm, 0.0).accepted


def test_target_without_panel_is_accepted_with_warning():
    reply = desk_with(*IDLE_TEAM).request_start((2.0, 3.0), 'dstar_lite', 0.0)
    assert reply.accepted
    assert 'Uyarı' in reply.message


def test_second_mission_needs_a_reset():
    desk = desk_with(*[MissionPhase.COMPLETED] * 3)
    reply = desk.request_start(STATION, 'astar', 0.0)
    assert not reply.accepted
    assert 'sıfırlayın' in reply.message


def test_stop_stays_engaged_until_released():
    desk = desk_with(*IDLE_TEAM)
    assert desk.request_stop(True)[1] == [DeskCommand.ENGAGE_STOP]
    assert not desk.request_start(STATION, 'astar', 0.0).accepted
    assert desk.summary(0.0).phase is MissionPhase.EMERGENCY_STOP
    assert desk.request_stop(False)[1] == [DeskCommand.RELEASE_STOP]
    assert desk.request_start(STATION, 'astar', 0.0).accepted


def test_reset_stops_then_clears_then_releases():
    desk = desk_with(*[MissionPhase.NAVIGATING] * 3)
    assert desk.request_reset(10.0)[1] == [DeskCommand.ENGAGE_STOP]
    assert desk.tick(10.9) == []
    assert desk.tick(11.0) == [DeskCommand.RESET_ROBOTS]
    assert desk.tick(11.5) == []
    assert desk.tick(12.0) == [DeskCommand.RELEASE_STOP]
    assert desk.state is DeskState.READY
    report_all(desk, IDLE_TEAM, 12.1)
    assert desk.request_start(STATION, 'astar', 12.2).accepted


def test_commands_are_refused_during_reset():
    desk = desk_with(*IDLE_TEAM)
    desk.request_reset(0.0)
    assert desk.request_stop(False)[1] == []
    assert not desk.request_reset(0.1)[0].accepted
    assert not desk.request_start(STATION, 'astar', 0.1).accepted


def test_summary_counts_robots():
    phases = [MissionPhase.COMPLETED, MissionPhase.INACTIVE, MissionPhase.NAVIGATING]
    summary = desk_with(*phases, leader_id=3, epoch=2).summary(0.0)
    counts = (summary.total, summary.completed, summary.inactive, summary.remaining)
    assert counts == (3, 1, 1, 1)
    assert (summary.leader_id, summary.epoch) == (3, 2)
    assert summary.phase is MissionPhase.NAVIGATING


def test_lost_robot_counts_as_inactive():
    desk = desk_with(*[MissionPhase.NAVIGATING] * 3)
    report_all(desk, [MissionPhase.NAVIGATING] * 2, 3.0, leader_id=1, epoch=1)
    summary = desk.summary(3.0)
    assert (summary.inactive, summary.remaining) == (1, 2)


@pytest.mark.parametrize(
    ('phases', 'expected'),
    [
        (IDLE_TEAM, MissionPhase.IDLE),
        ([MissionPhase.COMPLETED] * 3, MissionPhase.COMPLETED),
        ([MissionPhase.COMPLETED, MissionPhase.INACTIVE], MissionPhase.COMPLETED),
        ([MissionPhase.INACTIVE] * 3, MissionPhase.INACTIVE),
        ([MissionPhase.LEADER_ELECTION] * 3, MissionPhase.LEADER_ELECTION),
        ([MissionPhase.EMERGENCY_STOP] * 3, MissionPhase.EMERGENCY_STOP),
    ],
)
def test_overall_phase(phases, expected):
    assert desk_with(*phases).summary(0.0).phase is expected


def test_empty_team_is_idle():
    assert MissionDesk(SETTINGS).summary(0.0).phase is MissionPhase.IDLE
