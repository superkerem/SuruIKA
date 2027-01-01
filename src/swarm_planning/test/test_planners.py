import math
import random

import pytest
from swarm_common.types import ReplanTrigger

from swarm_planning.astar import AStarPlanner
from swarm_planning.dstar_lite import DStarLitePlanner
from swarm_planning.global_planner import GlobalPlanner
from swarm_planning.planning_grid import DIAGONAL_COST, STRAIGHT_COST, PlanningGrid
from swarm_planning.route_manager import PLANNERS, PlanningSettings, RouteManager

SETTINGS = PlanningSettings(
    arena_size=8.0,
    grid_resolution=0.1,
    inflation_radius=0.25,
    relaxed_inflation_radius=0.15,
    path_deviation_threshold=1.0,
    retry_period=1.0,
)


def create_grid(size=8.0, inflation=0.25):
    return PlanningGrid(size, 0.1, inflation)


def wall(column, rows):
    return [(column, row) for row in rows]


def route_cost(grid, route):
    total = 0
    for first, second in zip(route.indices, route.indices[1:], strict=False):
        move = next(m for m in grid.moves if first + m[0] == second)
        assert grid.can_move(first, move[1], move[2], move[0])
        total += move[3]
    return total


@pytest.mark.parametrize('planner_type', [AStarPlanner, DStarLitePlanner])
def test_open_field_uses_octile_distance(planner_type):
    grid = create_grid()
    start, goal = grid.index_of(-2.0, 0.0), grid.index_of(2.0, 1.0)
    route = planner_type(grid, goal).search(start)
    assert route.cost == 10 * DIAGONAL_COST + 30 * STRAIGHT_COST == grid.heuristic(start, goal)
    assert (route.indices[0], route.indices[-1]) == (start, goal)


@pytest.mark.parametrize('planner_type', [AStarPlanner, DStarLitePlanner])
def test_closed_wall_has_no_route(planner_type):
    grid = create_grid()
    grid.add_obstacles(wall(0, range(-40, 40)))
    assert planner_type(grid, grid.index_of(2.0, 0.0)).search(grid.index_of(-2.0, 0.0)) is None


@pytest.mark.parametrize('seed', range(12))
def test_planners_stay_equivalent_while_the_map_changes(seed):
    rng = random.Random(seed)
    grid = create_grid(6.0, 0.1)
    goal = grid.index_of(2.55, 2.55)
    astar, dstar = AStarPlanner(grid, goal), DStarLitePlanner(grid, goal)
    position = grid.index_of(-2.55, -2.55)
    for step in range(60):
        cells = [(rng.randrange(-24, 24), rng.randrange(-24, 24)) for _ in range(8)]
        changed = grid.add_obstacles(cells, virtual=step % 3 == 0)
        if step % 7 == 6:
            changed += grid.clear_virtual_obstacles()
        dstar.notify_changes(changed)
        start = grid.nearest_free(position)
        first, second = astar.search(start), dstar.search(start)
        assert (first is None) == (second is None)
        if first is None:
            break
        assert first.cost == second.cost
        assert route_cost(grid, first) == first.cost
        assert route_cost(grid, second) == second.cost
        position = second.indices[min(2, len(second.indices) - 1)]


def test_dstar_lite_reuses_previous_search():
    grid = create_grid(20.0)
    grid.add_obstacles([(x, y) for x in range(-40, 60, 20) for y in range(-60, 40)])
    grid.add_obstacles([(x, y) for x in range(-30, 60, 20) for y in range(-40, 60)])
    start, goal = grid.index_of(-8.0, 0.0), grid.index_of(8.0, 0.0)
    incremental = DStarLitePlanner(grid, goal)
    initial = incremental.search(start)
    changed = grid.add_obstacles([(-60, 5), (-60, 6)])
    incremental.notify_changes(changed)
    update = incremental.search(start)
    fresh = DStarLitePlanner(grid, goal).search(start)
    assert update.cost == fresh.cost
    assert update.expansions < fresh.expansions / 5
    assert initial.expansions > 1000


def test_obstacles_are_inflated_by_safety_radius():
    grid = create_grid()
    grid.add_obstacles([(0, 0)])
    centre = grid.point_of(grid.index_of(0.05, 0.05))
    for index in range(grid.size):
        point = grid.point_of(index)
        if max(abs(point[0]), abs(point[1])) < 3.0:
            assert grid.is_free(index) == (math.dist(point, centre) > 0.25)


def test_virtual_obstacles_can_be_removed():
    grid = create_grid()
    blocked = grid.add_obstacles([(0, 0)], virtual=True)
    assert sorted(grid.clear_virtual_obstacles()) == sorted(blocked)
    assert all(grid.is_free(index) for index in blocked)


def test_planners_share_one_interface():
    assert set(PLANNERS) == {'astar', 'dstar_lite'}
    assert all(issubclass(planner, GlobalPlanner) for planner in PLANNERS.values())


def create_manager(algorithm='astar'):
    manager = RouteManager(SETTINGS)
    manager.set_mission(algorithm, (3.0, 0.0))
    return manager


def lead_and_plan(manager, position=(-3.0, 0.0)):
    manager.set_leadership(True)
    return manager.plan(position, 0.0)


def test_followers_do_not_plan_but_keep_the_map():
    manager = create_manager()
    manager.add_obstacles(wall(0, range(-20, 20)))
    assert manager.due_trigger((-3.0, 0.0), 0.0) is None
    assert not manager.grid.is_free(manager.grid.index_of(0.05, 0.05))


@pytest.mark.parametrize('algorithm', ['astar', 'dstar_lite'])
def test_new_leader_plans_first_route(algorithm):
    manager = create_manager(algorithm)
    manager.set_leadership(True)
    assert manager.due_trigger((-3.0, 0.0), 0.0) is ReplanTrigger.NEW_LEADER
    report = manager.plan((-3.0, 0.0), 0.0)
    assert report.succeeded and report.initial
    assert report.duration_ms > 0.0
    assert manager.due_trigger((-3.0, 0.0), 0.1) is None


def test_only_obstacles_on_the_route_trigger_replanning():
    manager = create_manager()
    lead_and_plan(manager)
    manager.add_obstacles([(0, 20)])
    assert manager.due_trigger((-3.0, 0.0), 0.0) is None
    manager.add_obstacles([(0, 0)])
    assert manager.due_trigger((-3.0, 0.0), 0.0) is ReplanTrigger.NEW_OBSTACLE
    report = manager.plan((-3.0, 0.0), 0.0)
    assert not report.initial
    assert min(math.dist(point, (0.05, 0.05)) for point in report.points) > 0.25


def test_deviation_above_one_metre_triggers_replanning():
    manager = create_manager()
    lead_and_plan(manager)
    assert manager.due_trigger((0.0, 0.9), 0.0) is None
    assert manager.due_trigger((0.0, 1.2), 0.0) is ReplanTrigger.PATH_DEVIATION


def test_local_minimum_triggers_replanning():
    manager = create_manager()
    lead_and_plan(manager)
    manager.report_local_minimum()
    assert manager.due_trigger((-3.0, 0.0), 0.0) is ReplanTrigger.LOCAL_MINIMUM


def test_cells_marked_by_a_stuck_leader_report_local_minimum():
    manager = create_manager()
    lead_and_plan(manager)
    manager.add_obstacles([(-27, y) for y in range(-2, 3)], virtual=True)
    assert manager.due_trigger((-3.0, 0.0), 0.0) is ReplanTrigger.LOCAL_MINIMUM


def test_failed_plan_is_retried_after_period():
    manager = create_manager()
    manager.add_obstacles(wall(0, range(-40, 40)))
    assert not lead_and_plan(manager).succeeded
    assert manager.due_trigger((-3.0, 0.0), 0.5) is None
    assert manager.due_trigger((-3.0, 0.0), 1.0) is ReplanTrigger.NEW_LEADER


def test_unknown_algorithm_is_rejected():
    with pytest.raises(ValueError, match='rrt'):
        RouteManager(SETTINGS).set_mission('rrt', (0.0, 0.0))
