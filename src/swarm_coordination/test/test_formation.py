import itertools
import math

import pytest
from swarm_common.grid import ObstacleField
from swarm_common.types import Formation, MissionPhase, Pose2D

from swarm_coordination.formation import (
    FormationSelector,
    FormationSettings,
    assign_slots,
    close_gaps,
    corridor_width,
    formation_lag,
    formation_width,
    slot_parameters,
    slot_pose,
)
from swarm_coordination.guidance import FollowerGuidance, GuidanceSettings, LeaderTrail
from swarm_coordination.membership import Member


GUIDANCE = GuidanceSettings(
    trail_spacing=0.1,
    trail_lookahead=0.6,
    trail_view_distance=1.5,
    yield_distance=1.0,
    yield_angle=math.radians(60.0),
    passing_offset=0.4,
)


class Reading:
    def __init__(self, degrees, distance):
        self.angle = math.radians(degrees)
        self.distance = distance


def settings(adaptive=False):
    return FormationSettings(
        distance=1.0,
        angle_deg=35.0,
        column_corridor_width=1.2,
        column_release_width=1.4,
        column_hold_time=2.0,
        corridor_margin=0.2,
        adaptive_corridor_width=adaptive,
    )


@pytest.mark.parametrize('yaw', [0.0, 0.7, -2.5])
def test_slot_pose_follows_l_psi_equations(yaw):
    leader = Pose2D(2.0, -1.0, yaw)
    slot = slot_pose(leader, 1.5, 0.4)
    assert slot.x == pytest.approx(2.0 + 1.5 * math.cos(yaw + 0.4))
    assert slot.y == pytest.approx(-1.0 + 1.5 * math.sin(yaw + 0.4))
    assert slot.yaw == yaw


def test_v_formation_is_symmetric_behind_the_leader():
    slots = [
        slot_pose(Pose2D(0.0, 0.0), *slot_parameters(i, Formation.V, settings())) for i in range(4)
    ]
    depth, half_width = math.cos(math.radians(35.0)), math.sin(math.radians(35.0))
    expected = [(-1, -1), (-1, 1), (-2, -2), (-2, 2)]
    for slot, (rows, sides) in zip(slots, expected, strict=True):
        assert slot.x == pytest.approx(rows * depth)
        assert slot.y == pytest.approx(sides * half_width)


@pytest.mark.parametrize('team_size', [3, 5, 7, 10, 15])
@pytest.mark.parametrize('formation', list(Formation))
def test_slots_never_overlap_in_larger_teams(team_size, formation):
    leader = Pose2D(3.0, -2.0, 0.8)
    parameters = [slot_parameters(i, formation, settings()) for i in range(team_size - 1)]
    per_row = 2 if formation is Formation.V else 1
    expected_lengths = [i // per_row + 1.0 for i in range(team_size - 1)]
    assert [length for length, _ in parameters] == expected_lengths
    points = [leader.point, *(slot_pose(leader, *p).point for p in parameters)]
    closest = min(math.dist(a, b) for a, b in itertools.combinations(points, 2))
    assert closest == pytest.approx(1.0)


@pytest.mark.parametrize('team_size', [5, 7, 10])
def test_every_follower_gets_its_own_slot(team_size):
    followers = [
        Member(i, Pose2D(-0.6 * (i % 3), 0.6 * (i // 3)), 1.0, MissionPhase.NAVIGATING)
        for i in range(2, team_size + 1)
    ]
    order = assign_slots(Pose2D(0.0, 0.0), followers, Formation.V, settings())
    assert sorted(order) == [member.robot_id for member in followers]


def test_column_places_followers_in_one_line():
    for index in range(3):
        slot = slot_pose(
            Pose2D(0.0, 0.0), *slot_parameters(index, Formation.COLUMN, settings())
        )
        assert (slot.x, slot.y) == pytest.approx((-(index + 1.0), 0.0))


def test_gaps_are_closed_in_order():
    assert close_gaps([4, 2, 5, 3], {4, 5, 3}) == [4, 5, 3]
    assert close_gaps([4, 2], {4, 2, 6}) == [4, 2, 6]


def test_nearest_followers_take_the_slots():
    followers = [
        Member(2, Pose2D(-1.0, 0.8), 1.0, MissionPhase.NAVIGATING),
        Member(3, Pose2D(-1.0, -0.8), 1.0, MissionPhase.NAVIGATING),
    ]
    assert assign_slots(Pose2D(0.0, 0.0), followers, Formation.V, settings()) == [3, 2]


def test_corridor_width_uses_lateral_distances():
    readings = [Reading(-60, 0.5), Reading(-30, 1.4), Reading(0, 3.0), Reading(30, 0.9)]
    expected = 0.5 * math.sin(math.radians(60)) + 0.9 * math.sin(math.radians(30))
    assert corridor_width(readings) == pytest.approx(expected)
    assert corridor_width([Reading(-60, math.inf), Reading(60, 0.3)]) == math.inf


def test_column_starts_below_corridor_limit():
    selector = FormationSelector(settings())
    assert not selector.update(1.2, 2, 0.0)
    assert selector.update(1.19, 2, 0.1)
    assert selector.formation is Formation.COLUMN


def test_v_formation_returns_after_hold_time():
    selector = FormationSelector(settings())
    selector.update(1.0, 2, 0.0)
    assert not selector.update(1.3, 2, 1.0)
    assert not selector.update(3.0, 2, 2.0)
    assert not selector.update(3.0, 2, 3.9)
    assert selector.update(3.0, 2, 4.0)
    assert selector.formation is Formation.V


def test_adaptive_limit_grows_with_team_size():
    assert formation_width(2, settings()) == pytest.approx(1.147, abs=1e-3)
    assert not FormationSelector(settings()).update(2.0, 4, 0.0)
    assert FormationSelector(settings(adaptive=True)).update(2.0, 4, 0.0)


def test_formation_lag_is_the_largest_slot_error():
    poses = [Pose2D(-0.819, -0.574), Pose2D(-0.819, 1.574), None]
    lag = formation_lag(Pose2D(0.0, 0.0), poses, Formation.V, settings())
    assert lag == pytest.approx(1.0, abs=0.01)


def test_follower_uses_leader_trail_when_slot_is_hidden():
    obstacles = ObstacleField(0.1, 0.2)
    guidance = FollowerGuidance(GUIDANCE, obstacles)
    trail = LeaderTrail(0.1)
    for step in range(41):
        trail.record((step * 0.1, 0.0))
    pose, leader, slot = Pose2D(0.0, 0.0), Pose2D(4.0, 0.0), Pose2D(3.2, -0.6)
    assert guidance.target(pose, leader, slot, trail, 1.0) == slot
    obstacles.add([(x, y) for x in range(14, 17) for y in range(-10, -1)])
    target = guidance.target(pose, leader, slot, trail, 1.0)
    assert target.point == pytest.approx((1.2, 0.0), abs=0.11)


def test_follower_retreats_when_leader_turns_back_in_a_corridor():
    obstacles = ObstacleField(0.1, 0.2)
    guidance = FollowerGuidance(GUIDANCE, obstacles)
    trail = LeaderTrail(0.1)
    for step in range(31):
        trail.record((step * 0.1, 0.0))
    pose, returning = Pose2D(2.2, 0.0), Pose2D(3.0, 0.0, math.pi)
    slot = Pose2D(4.0, 0.0, math.pi)
    assert guidance.target(pose, returning, slot, trail, 1.0) == slot
    obstacles.add([(x, y) for x in range(0, 50) for y in (-4, 4)])
    retreat = guidance.target(pose, returning, slot, trail, 1.0)
    assert retreat.x == pytest.approx(1.6, abs=0.11)
