import ast
import math
from pathlib import Path

import pytest

from swarm_common.angles import to_body_frame, wrap_angle
from swarm_common.grid import GridIndexer, ObstacleField
from swarm_common.types import LeadershipTracker, Pose2D

ROS_MODULES = {'rclpy', 'ament_index_python', 'rosidl_runtime_py', 'swarm_interfaces'}


def test_angles_are_wrapped():
    assert wrap_angle(3.0 * math.pi / 2.0) == pytest.approx(-math.pi / 2.0)


def test_body_frame_points_forward_along_heading():
    x, y = to_body_frame(Pose2D(1.0, 1.0, math.pi / 2.0), (1.0, 3.0))
    assert (x, y) == pytest.approx((2.0, 0.0))


def test_negative_coordinates_use_floor():
    indexer = GridIndexer(0.1)
    assert indexer.cell_of(-0.05, 0.05) == (-1, 0)
    assert indexer.centre_of((-1, 0)) == pytest.approx((-0.05, 0.05))


@pytest.mark.parametrize('end', [(1.05, 0.05), (-0.95, -0.75), (0.05, 0.95), (0.55, -0.35)])
def test_segment_cells_are_connected(end):
    indexer = GridIndexer(0.1)
    cells = indexer.cells_along((0.05, 0.05), end)
    assert cells[0] == indexer.cell_of(0.05, 0.05)
    assert cells[-1] == indexer.cell_of(*end)
    assert all(
        abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1 for a, b in zip(cells, cells[1:], strict=False)
    )


def test_obstacle_field_blocks_line_of_sight():
    field = ObstacleField(0.1, 0.15)
    assert field.is_segment_free((0.0, 0.0), (2.0, 0.0))
    field.add([(10, 0)])
    assert not field.is_segment_free((0.0, 0.0), (2.0, 0.0))
    assert field.is_segment_free((0.0, 0.5), (2.0, 0.5))
    assert field.nearest_occupied((0.8, 0.0), 0.3) == [pytest.approx((1.05, 0.05))]


def test_leadership_tracker_prefers_newer_epoch_then_score():
    tracker = LeadershipTracker()
    assert tracker.announce(1, 1, 0.2, 10.0)
    assert not tracker.announce(1, 1, 0.2, 11.0)
    assert not tracker.announce(2, 1, 0.1, 12.0)
    assert tracker.announce(3, 1, 0.3, 13.0)
    assert tracker.announce(2, 2, -0.5, 14.0)
    assert not tracker.announce(3, 1, 0.9, 15.0)
    assert (tracker.leader_id, tracker.epoch, tracker.since) == (2, 2, 14.0)


def test_core_modules_do_not_import_ros():
    packages = ('common', 'perception', 'coordination', 'planning', 'mission', 'control')
    source_root = Path(__file__).parents[2]
    wrappers = {'node.py', 'runner.py'}
    for name in (f'swarm_{package}' for package in packages):
        for path in (source_root / name / name).glob('*.py'):
            if path.name in wrappers or path.name.endswith('_node.py'):
                continue
            imported = set()
            for item in ast.walk(ast.parse(path.read_text(encoding='utf-8'))):
                if isinstance(item, ast.Import):
                    imported.update(alias.name for alias in item.names)
                elif isinstance(item, ast.ImportFrom):
                    imported.add(item.module)
            ros = [
                module
                for module in imported
                if module.split('.')[0] in ROS_MODULES or module.split('.')[0].endswith('_msgs')
            ]
            assert ros == [], path
