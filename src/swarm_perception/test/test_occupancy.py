import math

import pytest
from swarm_common.types import Pose2D

from swarm_perception.occupancy import LogOddsMap, MapSettings, RangeReading, log_odds

SETTINGS = MapSettings(
    hit_probability=0.8,
    miss_probability=0.45,
    occupied_probability=0.85,
    min_probability=0.05,
    max_probability=0.97,
    max_range=3.0,
    peer_mask_radius=0.25,
)
ORIGIN = Pose2D(0.05, 0.05, 0.0)
AHEAD = [RangeReading(0.0, 1.0)]
HIT_CELL = (10, 0)


def create_map():
    return LogOddsMap(0.1, 20.0, SETTINGS)


def test_log_odds_of_even_probability_is_zero():
    assert log_odds(0.5) == 0.0
    assert log_odds(0.8) == pytest.approx(math.log(4.0))


def test_update_adds_log_odds():
    grid = create_map()
    grid.update_cell((3, 4), log_odds(0.8))
    grid.update_cell((3, 4), log_odds(0.6))
    assert grid.value((3, 4)) == pytest.approx(log_odds(0.8) + log_odds(0.6))


def test_values_are_limited():
    grid = create_map()
    for _ in range(100):
        grid.update_cell((0, 0), log_odds(0.8))
        grid.update_cell((1, 0), log_odds(0.2))
    assert grid.value((0, 0)) == pytest.approx(log_odds(0.97))
    assert grid.value((1, 0)) == pytest.approx(log_odds(0.05))


def test_cell_is_reported_once_after_crossing_threshold():
    grid = create_map()
    assert grid.integrate_scan(ORIGIN, 0.0, AHEAD) == {}
    assert set(grid.integrate_scan(ORIGIN, 0.0, AHEAD)) == {HIT_CELL}
    assert grid.integrate_scan(ORIGIN, 0.0, AHEAD) == {}
    assert grid.occupied == {HIT_CELL}


def test_ray_clears_cells_before_the_hit():
    grid = create_map()
    grid.integrate_scan(ORIGIN, 0.0, AHEAD)
    assert grid.value((5, 0)) < 0.0 < grid.value(HIT_CELL)
    assert grid.value((11, 0)) == 0.0


def test_missing_echo_marks_only_free_space():
    grid = create_map()
    for _ in range(5):
        assert grid.integrate_scan(ORIGIN, 0.0, [RangeReading(0.0, math.inf)]) == {}
    assert grid.value((20, 0)) < 0.0
    assert grid.occupied == set()


def test_sensor_offset_and_heading_are_applied():
    grid = create_map()
    pose = Pose2D(0.05, 0.05, math.pi / 2.0)
    for _ in range(2):
        fresh = grid.integrate_scan(pose, 0.1, [RangeReading(math.radians(-30.0), 1.0)])
    assert set(fresh) == {(5, 10)}


def test_peer_robots_are_not_mapped():
    grid = create_map()
    for _ in range(5):
        grid.integrate_scan(ORIGIN, 0.0, AHEAD, peers=[Pose2D(1.15, 0.05)])
    assert grid.occupied == set()


def test_received_cells_are_merged_without_double_counting():
    grid = create_map()
    received = {(4, 4): 2.0, (5, 5): 0.5}
    assert set(grid.merge(received)) == {(4, 4)}
    assert grid.merge(received) == {}
    assert grid.value((4, 4)) == 2.0
    assert grid.value((5, 5)) == 0.5


def test_merged_map_survives_leader_change():
    first, second = create_map(), create_map()
    for _ in range(2):
        shared = first.integrate_scan(ORIGIN, 0.0, AHEAD)
    second.merge(shared)
    assert second.occupied == first.occupied
