import math
import random
from dataclasses import dataclass, field

from swarm_sim.geometry import Box
from swarm_sim.grid_search import OccupancyGrid, find_path_length

ALGORITHMS = ('astar', 'dstar_lite')
GRID_RESOLUTION = 0.1
INFLATION_RADIUS = 0.25
ZONE_CLEARANCE = 0.4
ROBOT_SPACING = 0.6
MAX_START_YAW = 0.3
MIN_BATTERY = 0.7
MAX_SCENARIO_ATTEMPTS = 200
MAX_PLACEMENT_TRIES = 2000


class ScenarioError(RuntimeError):
    pass


@dataclass(frozen=True)
class Arena:
    name: str
    size: float
    start_zone: Box
    station: Box
    approach_depth: float
    box_side_range: tuple

    @property
    def target(self):
        return self.station.x - self.station.length / 2.0, self.station.y

    @property
    def approach_zone(self):
        target_x, target_y = self.target
        centre_x = target_x - self.approach_depth / 2.0
        depth = self.approach_depth + 2.0 * self.station.length
        return Box(centre_x, target_y, depth, self.station.width)

    @property
    def path_goal(self):
        target_x, target_y = self.target
        return target_x - 2.0 * INFLATION_RADIUS, target_y


ARENAS = {
    'sim': Arena(
        name='sim',
        size=20.0,
        start_zone=Box(-8.0, 0.0, 2.6, 6.0),
        station=Box(9.0, 0.0, 0.1, 4.0),
        approach_depth=2.5,
        box_side_range=(0.8, 2.0),
    ),
    'field': Arena(
        name='field',
        size=6.0,
        start_zone=Box(-2.1, 0.0, 1.0, 2.4),
        station=Box(2.7, 0.0, 0.1, 1.5),
        approach_depth=1.0,
        box_side_range=(0.4, 0.8),
    ),
}


@dataclass(frozen=True)
class RobotStart:
    name: str
    x: float
    y: float
    yaw: float
    battery: float


@dataclass(frozen=True)
class Scenario:
    arena: Arena
    robots: int
    density: float
    algorithm: str
    seed: int
    starts: list = field(default_factory=list)
    obstacles: list = field(default_factory=list)
    path_length: float = 0.0
    attempts: int = 1
    measured_layout: bool = False

    @property
    def name(self):
        kind = 'layout' if self.measured_layout else f'rho{round(self.density * 1000):03d}'
        return f'{self.arena.name}_n{self.robots}_{kind}_{self.algorithm}_seed{self.seed}'

    @property
    def actual_density(self):
        return sum(box.area for box in self.obstacles) / self.arena.size**2


def _stream(*parts):
    return random.Random(':'.join(str(part) for part in parts))


def _rounded_box(x, y, length, width, yaw):
    return Box(round(x, 4), round(y, 4), round(length, 4), round(width, 4), round(yaw, 4))


def _sample_box_sizes(rng, arena, density):
    target_area = density * arena.size**2
    sizes = []
    total = 0.0
    while total < target_area:
        size = rng.uniform(*arena.box_side_range), rng.uniform(*arena.box_side_range)
        sizes.append(size)
        total += size[0] * size[1]
    if not sizes:
        return []
    scale = math.sqrt(target_area / total)
    scaled = [(length * scale, width * scale) for length, width in sizes]
    return sorted(scaled, key=lambda size: size[0] * size[1], reverse=True)


def _place_boxes(rng, arena, density):
    reserved = [
        arena.start_zone.grown(ZONE_CLEARANCE),
        arena.approach_zone.grown(ZONE_CLEARANCE),
    ]
    half_size = arena.size / 2.0
    boxes = []
    for length, width in _sample_box_sizes(rng, arena, density):
        for _ in range(MAX_PLACEMENT_TRIES):
            candidate = _rounded_box(
                rng.uniform(-half_size, half_size),
                rng.uniform(-half_size, half_size),
                length,
                width,
                rng.uniform(0.0, math.pi / 2.0),
            )
            if not candidate.inside_square(half_size):
                continue
            if any(candidate.overlaps(other) for other in (*reserved, *boxes)):
                continue
            boxes.append(candidate)
            break
        else:
            return None
    return boxes


def build_grid(arena, obstacles):
    grid = OccupancyGrid(arena.size, GRID_RESOLUTION)
    grid.block_border(INFLATION_RADIUS)
    for box in (arena.station, *obstacles):
        grid.block_box(box, INFLATION_RADIUS)
    return grid


def _find_reference_path(arena, obstacles):
    start = arena.start_zone.x, arena.start_zone.y
    return find_path_length(build_grid(arena, obstacles), start, arena.path_goal)


def _generate_obstacles(arena, density, seed):
    for attempt in range(1, MAX_SCENARIO_ATTEMPTS + 1):
        rng = _stream('obstacles', arena.name, f'{density:.4f}', seed, attempt)
        obstacles = _place_boxes(rng, arena, density)
        if obstacles is None:
            continue
        path_length = _find_reference_path(arena, obstacles)
        if path_length is not None:
            return obstacles, path_length, attempt
    raise ScenarioError(
        f'no passable world found for arena={arena.name} density={density} seed={seed}'
    )


def _place_robots(arena, count, seed):
    zone = arena.start_zone
    for attempt in range(1, MAX_SCENARIO_ATTEMPTS + 1):
        rng = _stream('starts', arena.name, seed, attempt)
        starts = []
        for index in range(1, count + 1):
            for _ in range(MAX_PLACEMENT_TRIES):
                x = round(rng.uniform(zone.x - zone.length / 2.0, zone.x + zone.length / 2.0), 4)
                y = round(rng.uniform(zone.y - zone.width / 2.0, zone.y + zone.width / 2.0), 4)
                if all(math.hypot(x - s.x, y - s.y) >= ROBOT_SPACING for s in starts):
                    break
            else:
                break
            yaw = round(rng.uniform(-MAX_START_YAW, MAX_START_YAW), 4)
            battery = round(rng.uniform(MIN_BATTERY, 1.0), 4)
            starts.append(RobotStart(f'robot_{index}', x, y, yaw, battery))
        if len(starts) == count:
            return starts
    raise ScenarioError(f'{count} robots do not fit into the start zone of arena={arena.name}')


def _check_layout(arena, obstacles):
    reserved = [arena.start_zone.grown(INFLATION_RADIUS), arena.station]
    for box in obstacles:
        if not box.inside_square(arena.size / 2.0):
            raise ScenarioError(f'measured obstacle lies outside the arena: {box}')
        if any(box.overlaps(zone) for zone in reserved):
            raise ScenarioError(f'measured obstacle blocks the start zone or the station: {box}')


def generate_scenario(robots, density, algorithm, seed, arena_name='sim', layout=None):
    if algorithm not in ALGORITHMS:
        raise ScenarioError(f'unknown algorithm: {algorithm}')
    if arena_name not in ARENAS:
        raise ScenarioError(f'unknown arena: {arena_name}')
    if robots < 1:
        raise ScenarioError('at least one robot is required')
    if not 0.0 <= density < 0.5:
        raise ScenarioError('density must be in [0, 0.5)')

    arena = ARENAS[arena_name]
    starts = _place_robots(arena, robots, seed)
    if layout is None:
        obstacles, path_length, attempts = _generate_obstacles(arena, density, seed)
    else:
        obstacles, attempts = list(layout), 1
        _check_layout(arena, obstacles)
        path_length = _find_reference_path(arena, obstacles)
        if path_length is None:
            raise ScenarioError('measured layout has no path from start to target')

    return Scenario(
        arena=arena,
        robots=robots,
        density=density,
        algorithm=algorithm,
        seed=seed,
        starts=starts,
        obstacles=obstacles,
        path_length=path_length,
        attempts=attempts,
        measured_layout=layout is not None,
    )
