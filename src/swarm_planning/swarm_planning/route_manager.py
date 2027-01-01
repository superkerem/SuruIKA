import math
import time
from dataclasses import dataclass

from swarm_common.types import ReplanTrigger

from swarm_planning.astar import AStarPlanner
from swarm_planning.dstar_lite import DStarLitePlanner
from swarm_planning.planning_grid import PlanningGrid

PLANNERS = {'astar': AStarPlanner, 'dstar_lite': DStarLitePlanner}


@dataclass(frozen=True)
class PlanningSettings:
    arena_size: float
    grid_resolution: float
    inflation_radius: float
    relaxed_inflation_radius: float
    path_deviation_threshold: float
    retry_period: float


@dataclass(frozen=True)
class PlanningReport:
    points: tuple
    trigger: ReplanTrigger
    initial: bool
    duration_ms: float
    expansions: int

    @property
    def succeeded(self):
        return bool(self.points)


class PlanningLayer:
    def __init__(self, settings, inflation_radius):
        self.grid = PlanningGrid(settings.arena_size, settings.grid_resolution, inflation_radius)
        self._algorithm = None
        self._planner = None

    def set_algorithm(self, algorithm):
        self._algorithm = algorithm
        self._planner = None

    def add_obstacles(self, cells, virtual):
        return self._notify(self.grid.add_obstacles(cells, virtual))

    def clear_virtual_obstacles(self):
        self._notify(self.grid.clear_virtual_obstacles())

    def search(self, position, target):
        goal = self.grid.nearest_free(self.grid.index_of(*target))
        start = self.grid.nearest_free(self.grid.index_of(*position))
        if goal is None or start is None:
            return None
        if self._planner is None or self._planner.goal != goal:
            self._planner = PLANNERS[self._algorithm](self.grid, goal)
        return self._planner.search(start)

    def _notify(self, changed):
        if self._planner is not None and changed:
            self._planner.notify_changes(changed)
        return changed


class RouteManager:
    def __init__(self, settings):
        self._settings = settings
        self._layers = [
            PlanningLayer(settings, settings.inflation_radius),
            PlanningLayer(settings, settings.relaxed_inflation_radius),
        ]
        self._active_layer = self._layers[0]
        self._algorithm = None
        self._goal = None
        self._route = ()
        self._route_cells = frozenset()
        self._pending = None
        self._retry_at = None
        self._active = False

    @property
    def grid(self):
        return self._layers[0].grid

    @property
    def algorithm(self):
        return self._algorithm

    def set_mission(self, algorithm, goal):
        if algorithm not in PLANNERS:
            raise ValueError(f'unknown planning algorithm: {algorithm}')
        self._algorithm = algorithm
        self._goal = goal
        for layer in self._layers:
            layer.set_algorithm(algorithm)
        self._forget_route()
        self._active = False

    def set_leadership(self, is_leader):
        if is_leader and not self._active:
            self._forget_route()
            self._pending = ReplanTrigger.NEW_LEADER
        if not is_leader:
            self._forget_route()
            self._pending = None
        self._active = is_leader

    def add_obstacles(self, cells, virtual=False):
        changes = {id(layer): layer.add_obstacles(cells, virtual) for layer in self._layers}
        if self._route_cells.intersection(changes[id(self._active_layer)]):
            trigger = ReplanTrigger.LOCAL_MINIMUM if virtual else ReplanTrigger.NEW_OBSTACLE
            self._request(trigger)

    def report_local_minimum(self):
        self._request(ReplanTrigger.LOCAL_MINIMUM)

    def due_trigger(self, position, now):
        if not self._active or self._goal is None:
            return None
        if self._retry_at is not None and now < self._retry_at:
            return None
        if self._pending is None and self._deviation(position) > self._deviation_limit:
            self._pending = ReplanTrigger.PATH_DEVIATION
        return self._pending

    def plan(self, position, now):
        trigger, initial = self._pending, not self._route
        started = time.perf_counter()
        route = self._search(position)
        if route is None:
            for layer in self._layers:
                layer.clear_virtual_obstacles()
            route = self._search(position)
        duration_ms = (time.perf_counter() - started) * 1000.0
        if route is None:
            self._retry_at = now + self._settings.retry_period
            return PlanningReport((), trigger, initial, duration_ms, 0)
        self._pending = self._retry_at = None
        self._route = tuple(self._active_layer.grid.point_of(index) for index in route.indices)
        self._route_cells = frozenset(route.indices)
        return PlanningReport(self._route, trigger, initial, duration_ms, route.expansions)

    @property
    def _deviation_limit(self):
        return self._settings.path_deviation_threshold

    def _search(self, position):
        for layer in self._layers:
            route = layer.search(position, self._goal)
            if route is not None:
                self._active_layer = layer
                return route
        return None

    def _request(self, trigger):
        if self._active and self._pending is None:
            self._pending = trigger

    def _deviation(self, position):
        return min((math.dist(position, point) for point in self._route), default=0.0)

    def _forget_route(self):
        self._route = ()
        self._route_cells = frozenset()
        self._retry_at = None
