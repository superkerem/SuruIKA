import math

import pytest

from swarm_mission.station import Station

STATION = Station(8.95, 0.0, math.pi, 4.0, 0.35, 0.75)
FIELD_STATION = Station(2.65, 0.0, math.pi, 1.5, 0.35, 0.75)


def test_slots_fit_on_the_panel():
    for station, count in ((STATION, 11), (FIELD_STATION, 4)):
        offsets = station.slot_offsets()
        assert len(offsets) == count
        assert max(map(abs, offsets)) <= station.width / 2.0
        assert sum(offsets) == pytest.approx(0.0)


def test_contact_pose_faces_the_panel():
    pose = STATION.contact_pose(-0.5)
    assert (pose.x, pose.y) == pytest.approx((8.95, 0.5))
    assert math.cos(pose.yaw) == pytest.approx(1.0)
    assert STATION.lateral_offset(pose.point) == pytest.approx(-0.5)
    assert STATION.standoff_point(-0.5, 0.5) == pytest.approx((8.45, 0.5))


def test_assignments_are_unique_and_do_not_cross():
    points = {1: (6.0, 0.1), 2: (6.0, 0.0), 3: (5.5, -0.1), 4: (5.0, 0.05)}
    slots = {i: STATION.assign_slot(i, points, []) for i in points}
    assert len(set(slots.values())) == len(points)
    lateral = sorted(points, key=lambda i: STATION.lateral_offset(points[i]))
    assert sorted(points, key=slots.get) == lateral


def test_occupied_slots_are_avoided():
    finished = [FIELD_STATION.contact_pose(-0.175).point, FIELD_STATION.contact_pose(0.525).point]
    slot = FIELD_STATION.assign_slot(1, {1: (1.5, 0.2)}, finished)
    assert slot == pytest.approx(0.175) or slot == pytest.approx(-0.525)
    assert slot not in (-0.175, 0.525)


def test_claimed_slot_is_detected():
    claim = STATION.contact_pose(0.35).point
    assert STATION.is_taken(0.35, [claim])
    assert not STATION.is_taken(0.0, [claim])


def test_crowded_panel_still_gives_a_slot():
    points = {i: (0.0, 0.1 * i) for i in range(6)}
    assert FIELD_STATION.assign_slot(5, points, []) in FIELD_STATION.slot_offsets()
