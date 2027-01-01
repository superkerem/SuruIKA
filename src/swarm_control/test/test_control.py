import itertools
import math
from pathlib import Path

import pytest
import yaml
from swarm_common.grid import GridIndexer
from swarm_common.types import MissionPhase, Pose2D

from swarm_control.controller import ControlInput, MotionController, RangeReading, SpeedSettings
from swarm_control.motion import STOPPED, Velocity, brake, limit
from swarm_control.potential_field import PotentialField, PotentialFieldSettings, repulsion
from swarm_control.progress import ProgressMonitor, cells_ahead
from swarm_control.tracking import FormationFollower, PurePursuit, TrackingGains, lookahead_point

GAINS = TrackingGains(
    lookahead_distance=0.6,
    turn_in_place_angle=math.radians(60.0),
    heading_gain=2.0,
    follow_linear_gain=2.5,
    follow_angular_gain=2.0,
    position_tolerance=0.05,
)
SPEEDS = SpeedSettings(
    max_speed=0.5,
    leader_speed_ratio=0.7,
    lag_tolerance=0.3,
    lag_limit=1.0,
    lag_speed_ratio=0.3,
    max_reverse_speed=0.1,
    max_angular_speed=2.0,
    approach_cruise_speed=0.25,
    approach_contact_speed=0.1,
    approach_slow_distance=0.5,
    approach_range_scale=0.5,
    approach_lookahead=0.3,
    brake_distance=0.15,
    peer_brake_distance=0.3,
    peer_slow_distance=0.6,
    peer_slow_ratio=0.5,
    peer_brake_angle=math.radians(60.0),
    approach_peer_clearance=0.2,
    recovery_stall_time=3.0,
    leader_recovery_stall_time=5.0,
    recovery_clearance=0.3,
    station_mask_distance=0.15,
    peer_mask_radius=0.25,
    follower_idle_distance=0.3,
    body_radius=0.1,
)
FIELD = PotentialFieldSettings(
    obstacle_range=0.6,
    robot_range=0.5,
    obstacle_gain=0.003,
    robot_gain=0.06,
    linear_coupling=0.5,
    angular_coupling=2.0,
    minimum_distance=0.1,
    passing_bias=3.0,
    priority_scale=0.3,
)
ORIGIN = Pose2D(0.0, 0.0, 0.0)
STRAIGHT_PATH = tuple((0.1 * i, 0.0) for i in range(100))
PERIOD = 0.05


def create_controller():
    return MotionController(GAINS, SPEEDS, FIELD, 0.1)


def leading(**changes):
    values = {
        'pose': ORIGIN,
        'phase': MissionPhase.NAVIGATING,
        'is_leader': True,
        'path': STRAIGHT_PATH,
    }
    return ControlInput(**{**values, **changes})


def move(pose, velocity):
    return Pose2D(
        pose.x + velocity.linear * PERIOD * math.cos(pose.yaw),
        pose.y + velocity.linear * PERIOD * math.sin(pose.yaw),
        pose.yaw + velocity.angular * PERIOD,
    )


def test_repulsion_formula():
    expected = 0.01 * (1 / 0.3 - 1 / 0.6) / 0.3**2
    assert repulsion(0.3, 0.6, 0.01) == pytest.approx(expected)
    assert repulsion(0.6, 0.6, 0.01) == 0.0
    assert repulsion(0.61, 0.6, 0.01) == 0.0


def test_repulsion_grows_as_distance_shrinks():
    forces = [repulsion(d, 0.6, 0.01) for d in (0.5, 0.4, 0.3, 0.2)]
    assert forces == sorted(forces)


def test_obstacle_force_points_away():
    field = PotentialField(FIELD)
    force = field.force([RangeReading(math.radians(30.0), 0.3)], [])
    assert force[0] < 0.0 and force[1] < 0.0


def test_robots_have_shorter_influence_than_obstacles():
    field = PotentialField(FIELD)
    assert field.force([], [(0.55, 0.0, 1.0)]) == (0.0, 0.0)
    assert field.force([RangeReading(0.0, 0.55)], [])[0] < 0.0


def test_oncoming_robots_keep_right():
    assert PotentialField(FIELD).force([], [(0.4, 0.0, 1.0)])[1] < 0.0


def test_velocity_is_limited():
    assert limit(Velocity(3.0, -9.0), 0.5, 0.1, 2.0) == Velocity(0.5, -2.0)
    assert limit(Velocity(-3.0, 0.0), 0.3, 0.1, 2.0) == Velocity(-0.1, 0.0)


def test_brake_removes_forward_speed_only():
    assert brake(Velocity(0.4, 0.3), 0.14, 0.15) == Velocity(0.0, 0.3)
    assert brake(Velocity(-0.1, 0.3), 0.14, 0.15) == Velocity(-0.1, 0.3)
    assert brake(Velocity(0.4, 0.3), 0.15, 0.15) == Velocity(0.4, 0.3)


def test_front_sensor_stops_the_robot():
    readings = (RangeReading(math.radians(-60.0), 2.0), RangeReading(0.0, 0.14))
    assert create_controller().command(leading(readings=readings)).linear <= 0.0


def test_station_does_not_brake_final_approach():
    seen = ControlInput(
        pose=Pose2D(8.75, 0.0),
        phase=MissionPhase.FINAL_APPROACH,
        approach_target=Pose2D(8.95, 0.0),
        readings=(RangeReading(0.0, 0.1),),
    )
    assert create_controller().command(seen).linear == pytest.approx(0.1)


def test_foreign_obstacle_still_repels_during_approach():
    seen = ControlInput(
        pose=Pose2D(7.0, 0.0),
        phase=MissionPhase.FINAL_APPROACH,
        approach_target=Pose2D(8.95, 0.0),
        readings=(RangeReading(0.0, 0.15),),
    )
    assert create_controller().command(seen).linear < 0.25


def test_approach_fits_into_timeout():
    controller = create_controller()
    pose, steps = Pose2D(6.95, 0.0), 0
    while pose.x < 8.85:
        seen = ControlInput(
            pose=pose, phase=MissionPhase.FINAL_APPROACH, approach_target=Pose2D(8.95, 0.0)
        )
        pose = move(pose, controller.command(seen))
        steps += 1
        assert steps * PERIOD < 20.0


@pytest.mark.parametrize(
    'phase',
    [
        MissionPhase.IDLE,
        MissionPhase.LEADER_ELECTION,
        MissionPhase.COMPLETED,
        MissionPhase.EMERGENCY_STOP,
        MissionPhase.INACTIVE,
    ],
)
def test_robot_stands_still_outside_motion_phases(phase):
    controller = create_controller()
    assert controller.command(leading(phase=phase)) == STOPPED
    assert not controller.wants_to_move(leading(phase=phase))


def test_operator_stop_overrides_motion():
    assert create_controller().command(leading(stop_requested=True)) == STOPPED


def test_lookahead_point_lies_ahead_on_the_path():
    assert lookahead_point(STRAIGHT_PATH, (1.0, 0.3), 0.6) == pytest.approx((1.6, 0.0))
    assert lookahead_point(STRAIGHT_PATH, (9.8, 0.0), 0.6) == STRAIGHT_PATH[-1]


def test_pure_pursuit_converges_to_the_path():
    pursuit, pose = PurePursuit(GAINS), Pose2D(0.0, 0.5, 0.0)
    for _ in range(400):
        pose = move(pose, pursuit.command(pose, STRAIGHT_PATH, 0.35))
    assert pose.x > 5.0
    assert abs(pose.y) < 0.02


def test_pure_pursuit_turns_in_place_when_facing_away():
    command = PurePursuit(GAINS).command(Pose2D(0.0, 0.0, 3.0), STRAIGHT_PATH, 0.35)
    assert command.linear == 0.0
    assert command.angular != 0.0


def test_follower_keeps_formation_error_below_target():
    follower, pose, target = FormationFollower(GAINS), Pose2D(-0.5, 0.2, 0.0), ORIGIN
    for _ in range(400):
        target = Pose2D(target.x + 0.35 * PERIOD, 0.0)
        pose = move(pose, follower.command(pose, target, 0.5))
    assert math.dist(pose.point, target.point) < 0.3


def test_leader_slows_down_for_lagging_followers():
    controller = create_controller()
    speeds = [controller.command(leading(formation_lag=lag)).linear for lag in (0.2, 0.6, 5.0)]
    assert speeds[0] == pytest.approx(0.35)
    assert speeds[2] == pytest.approx(0.35 * 0.3)
    assert speeds[2] < speeds[1] < speeds[0]


def test_stalled_robot_backs_out_only_if_the_rear_is_clear():
    controller = create_controller()
    follower = {'is_leader': False, 'formation_target': Pose2D(2.0, 0.0)}
    assert controller.command(leading(**follower, stall_time=2.9)).linear > 0.0
    assert controller.command(leading(**follower, stall_time=3.0)).linear == -0.1
    blocked = leading(**follower, stall_time=3.0, mapped_points=((-0.25, 0.0),))
    assert controller.command(blocked).linear > 0.0


def test_leader_marks_the_obstacle_before_backing_out():
    controller = create_controller()
    assert controller.command(leading(stall_time=4.9)).linear > 0.0
    assert controller.command(leading(stall_time=5.0)).linear == -0.1


def test_robot_enters_the_slot_between_finished_neighbours():
    neighbours = (Pose2D(8.85, 0.27), Pose2D(8.85, -0.35))
    seen = ControlInput(
        pose=Pose2D(8.6, 0.0),
        phase=MissionPhase.FINAL_APPROACH,
        approach_target=Pose2D(8.95, 0.0),
        peers=neighbours,
    )
    assert create_controller().command(seen).linear > 0.05


def test_waiting_leader_is_not_stopped_by_nearby_obstacles():
    readings = tuple(RangeReading(math.radians(a), 0.28) for a in (-60, 60))
    seen = leading(readings=readings, formation_lag=5.0)
    assert create_controller().command(seen).linear > 0.05


@pytest.mark.parametrize(('distance', 'expected'), [(0.29, 0.0), (0.45, 0.25), (0.7, 0.5)])
def test_robot_slows_down_behind_another_robot(distance, expected):
    follower = {'is_leader': False, 'formation_target': Pose2D(2.0, 0.0)}
    seen = leading(**follower, peers=(Pose2D(distance, 0.0),))
    assert create_controller().command(seen).linear <= expected + 1e-9


def test_robot_with_priority_is_pushed_less():
    peer = Pose2D(0.35, 0.25)
    follower = {'is_leader': False, 'formation_target': Pose2D(2.0, 0.0), 'peers': (peer,)}
    controller = create_controller()
    yielding = controller.command(leading(**follower))
    privileged = controller.command(leading(**follower, yielding_peers=(peer,)))
    assert abs(privileged.angular) < abs(yielding.angular)


def test_mapped_obstacle_beside_the_robot_repels():
    readings = tuple(RangeReading(math.radians(a), math.inf) for a in (-60, -30, 0, 30, 60))
    beside = leading(readings=readings, mapped_points=((0.0, 0.25),))
    assert create_controller().command(beside).angular < 0.0


@pytest.mark.parametrize('degrees', [*range(0, 150, 30), *range(240, 360, 30)])
def test_two_robots_pass_without_deadlock(degrees):
    controller, angle = create_controller(), math.radians(degrees)
    poses = [Pose2D(-1.0, 0.0, 0.0), Pose2D(math.cos(angle), math.sin(angle), angle + math.pi)]
    goals = [Pose2D(1.0, 0.0), Pose2D(-math.cos(angle), -math.sin(angle))]
    closest = math.inf
    for _ in range(400):
        commands = [
            controller.command(
                ControlInput(
                    pose=poses[i],
                    phase=MissionPhase.NAVIGATING,
                    formation_target=goals[i],
                    peers=(poses[1 - i],),
                )
            )
            for i in range(2)
        ]
        poses = [move(pose, command) for pose, command in zip(poses, commands, strict=True)]
        closest = min(closest, math.dist(poses[0].point, poses[1].point))
    assert all(math.dist(p.point, g.point) < 0.1 for p, g in zip(poses, goals, strict=True))
    assert closest > 0.2


def test_stall_time_counts_only_while_motion_is_wanted():
    monitor = ProgressMonitor(0.15)
    assert monitor.update((0.0, 0.0), True, 0.0) == 0.0
    assert monitor.update((0.1, 0.0), True, 5.0) == 5.0
    assert monitor.update((0.1, 0.0), False, 6.0) == 0.0
    assert monitor.update((0.1, 0.0), True, 8.0) == 2.0
    assert monitor.update((0.3, 0.0), True, 9.0) == 0.0


def test_cells_ahead_form_a_barrier():
    cells = cells_ahead(GridIndexer(0.1), Pose2D(0.05, 0.05, 0.0), 0.35, 0.2)
    assert {x for x, _ in cells} == {4}
    assert sorted(y for _, y in cells) == [-2, -1, 0, 1, 2]
    assert all(b - a == 1 for a, b in itertools.pairwise(sorted(y for _, y in cells)))


def test_tested_gains_match_the_parameter_file():
    path = Path(__file__).parents[2] / 'swarm_bringup' / 'config' / 'swarm_params.yaml'
    values = yaml.safe_load(path.read_text(encoding='utf-8'))['/**']['ros__parameters']
    for name in ('obstacle_gain', 'robot_gain', 'linear_coupling', 'passing_bias'):
        assert values['apf'][name] == getattr(FIELD, name)
    for name in ('leader_speed_ratio', 'peer_brake_distance', 'lag_tolerance'):
        assert values['motion'][name] == getattr(SPEEDS, name)
    assert values['max_speed_sim'] == SPEEDS.max_speed
    assert values['emergency_brake_distance'] == SPEEDS.brake_distance
