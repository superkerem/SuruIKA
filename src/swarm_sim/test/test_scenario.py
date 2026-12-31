import hashlib
import math
from pathlib import Path

import pytest
import yaml
from swarm_sim.geometry import Box
from swarm_sim.grid_search import OccupancyGrid, find_path_length
from swarm_sim.scenario import (
    ARENAS,
    ROBOT_SPACING,
    ZONE_CLEARANCE,
    ScenarioError,
    build_grid,
    generate_scenario,
)
from swarm_sim.world_writer import load_layout, render_world, write_scenario

PROTO_PATH = Path(__file__).parents[1] / 'protos' / 'SwarmRobot.proto'
FROZEN_WORLD_DIGEST = '1b7626ee5f07b03c93bc3dd07b93a618ff9302988033281038e66d1854b3fc7f'


def digest(scenario):
    return hashlib.sha256(render_world(scenario).encode('utf-8')).hexdigest()


def test_same_seed_gives_identical_world():
    first = generate_scenario(5, 0.2, 'astar', 11)
    second = generate_scenario(5, 0.2, 'astar', 11)
    assert first == second
    assert render_world(first) == render_world(second)


def test_world_is_reproducible_across_machines():
    assert digest(generate_scenario(5, 0.1, 'astar', 42)) == FROZEN_WORLD_DIGEST


def test_algorithms_share_the_same_world():
    astar = generate_scenario(3, 0.1, 'astar', 7)
    dstar = generate_scenario(3, 0.1, 'dstar_lite', 7)
    assert astar.obstacles == dstar.obstacles
    assert astar.starts == dstar.starts


def test_different_seeds_give_different_worlds():
    first = generate_scenario(3, 0.1, 'astar', 1)
    second = generate_scenario(3, 0.1, 'astar', 2)
    assert first.obstacles != second.obstacles
    assert first.starts != second.starts


def test_robot_count_does_not_change_obstacles():
    small = generate_scenario(3, 0.1, 'astar', 4)
    large = generate_scenario(10, 0.1, 'astar', 4)
    assert small.obstacles == large.obstacles


@pytest.mark.parametrize('seed', [1, 2, 3])
@pytest.mark.parametrize(
    ('arena_name', 'robots', 'density'),
    [
        ('sim', 3, 0.05),
        ('sim', 5, 0.10),
        ('sim', 7, 0.20),
        ('sim', 10, 0.30),
        ('sim', 15, 0.10),
        ('field', 3, 0.10),
        ('field', 3, 0.20),
    ],
)
def test_generated_world_is_valid(arena_name, robots, density, seed):
    scenario = generate_scenario(robots, density, 'astar', seed, arena_name)
    arena = scenario.arena
    boxes = scenario.obstacles

    assert scenario.actual_density == pytest.approx(density, abs=1e-3)
    assert all(box.inside_square(arena.size / 2.0) for box in boxes)
    assert not any(a.overlaps(b) for i, a in enumerate(boxes) for b in boxes[i + 1:])
    reserved = [
        arena.start_zone.grown(ZONE_CLEARANCE),
        arena.approach_zone.grown(ZONE_CLEARANCE),
        arena.station,
    ]
    assert not any(box.overlaps(zone) for box in boxes for zone in reserved)

    starts = scenario.starts
    assert [s.name for s in starts] == [f'robot_{i}' for i in range(1, robots + 1)]
    assert all(arena.start_zone.distance_to(s.x, s.y) <= 1e-9 for s in starts)
    assert all(
        math.hypot(a.x - b.x, a.y - b.y) >= ROBOT_SPACING
        for i, a in enumerate(starts)
        for b in starts[i + 1:]
    )

    grid = build_grid(arena, boxes)
    lengths = [find_path_length(grid, (s.x, s.y), arena.path_goal) for s in starts]
    assert all(length is not None for length in lengths)


def test_path_check_detects_closed_wall():
    grid = OccupancyGrid(6.0, 0.1)
    assert find_path_length(grid, (-2.0, 0.0), (2.0, 0.0)) == pytest.approx(4.0, abs=0.15)
    grid.block_box(Box(0.0, 0.0, 0.2, 6.0), 0.25)
    assert find_path_length(grid, (-2.0, 0.0), (2.0, 0.0)) is None


def test_path_check_uses_octile_metric():
    grid = OccupancyGrid(6.0, 0.1)
    length = find_path_length(grid, (-2.0, -2.0), (2.0, 2.0))
    assert length == pytest.approx(4.0 * math.sqrt(2.0), abs=0.2)


def test_rotated_boxes_overlap():
    box = Box(0.0, 0.0, 1.0, 1.0)
    assert not box.overlaps(Box(1.15, 0.0, 1.0, 1.0))
    assert box.overlaps(Box(1.15, 0.0, 1.0, 1.0, math.pi / 4.0))


@pytest.mark.parametrize(
    'arguments',
    [
        (3, 0.1, 'rrt', 1, 'sim'),
        (0, 0.1, 'astar', 1, 'sim'),
        (3, 0.9, 'astar', 1, 'sim'),
        (3, 0.1, 'astar', 1, 'moon'),
        (200, 0.1, 'astar', 1, 'sim'),
    ],
)
def test_invalid_requests_are_rejected(arguments):
    with pytest.raises(ScenarioError):
        generate_scenario(*arguments)


def test_measured_layout_reproduces_field(tmp_path):
    layout_path = tmp_path / 'layout.yaml'
    entry = {'x': 0.2, 'y': 0.4, 'length': 0.6, 'width': 0.4, 'yaw': 0.3}
    layout_path.write_text(yaml.safe_dump({'obstacles': [entry]}), encoding='utf-8')
    scenario = generate_scenario(3, 0.0, 'astar', 1, 'field', load_layout(layout_path))
    directory = write_scenario(scenario, tmp_path, PROTO_PATH)
    metadata = yaml.safe_load((directory / 'scenario.yaml').read_text(encoding='utf-8'))
    assert metadata['obstacles'] == [entry]
    assert metadata['measured_layout'] is True


def test_measured_layout_must_keep_start_free():
    with pytest.raises(ScenarioError):
        generate_scenario(3, 0.0, 'astar', 1, 'field', [Box(-2.1, 0.0, 0.5, 0.5)])


def test_written_scenario_is_self_contained(tmp_path):
    scenario = generate_scenario(3, 0.1, 'astar', 5)
    directory = write_scenario(scenario, tmp_path, PROTO_PATH)
    world = (directory / 'world.wbt').read_bytes()
    assert (directory / 'SwarmRobot.proto').read_bytes() == PROTO_PATH.read_bytes()
    assert b'http' not in world
    assert b'\r' not in world
    assert world.count(b'\nSwarmRobot {') == 3
    assert set(ARENAS) == {'sim', 'field'}
