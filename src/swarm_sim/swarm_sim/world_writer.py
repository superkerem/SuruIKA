import math
import shutil
from pathlib import Path

import yaml

from swarm_sim.geometry import Box

BATTERY_CAPACITY = 58600.0
BASIC_TIME_STEP = 10
WALL_THICKNESS = 0.1
WALL_HEIGHT = 0.3
STATION_HEIGHT = 0.5
PROTO_NAME = 'SwarmRobot.proto'
WORLD_NAME = 'world.wbt'
METADATA_NAME = 'scenario.yaml'
SUPERVISOR_NAME = 'simulation_supervisor'

FLOOR_COLOUR = '0.82 0.82 0.8'
WALL_COLOUR = '0.45 0.45 0.45'
OBSTACLE_COLOUR = '0.72 0.53 0.33'
STATION_COLOUR = '0.1 0.6 0.25'


def _number(value):
    text = f'{value:.6f}'.rstrip('0').rstrip('.')
    return '0' if text in ('', '-0') else text


def _static_box(name, box, height, colour, base=0.0):
    size = f'{_number(box.length)} {_number(box.width)} {_number(height)}'
    return f"""Solid {{
  translation {_number(box.x)} {_number(box.y)} {_number(base + height / 2.0)}
  rotation 0 0 1 {_number(box.yaw)}
  name "{name}"
  children [
    Shape {{
      appearance PBRAppearance {{
        baseColor {colour}
        roughness 1
        metalness 0
      }}
      geometry Box {{
        size {size}
      }}
    }}
  ]
  boundingObject Box {{
    size {size}
  }}
}}
"""


def _header(scenario):
    size = scenario.arena.size
    return f"""#VRML_SIM R2025a utf8

EXTERNPROTO "{PROTO_NAME}"

WorldInfo {{
  title "{scenario.name}"
  basicTimeStep {BASIC_TIME_STEP}
  randomSeed {scenario.seed}
  contactProperties [
    ContactProperties {{
      material1 "caster"
      coulombFriction [
        0
      ]
      bounce 0
    }}
    ContactProperties {{
      material1 "wheel"
      coulombFriction [
        1
      ]
      bounce 0
    }}
  ]
}}
Viewpoint {{
  orientation -0.5773502691896258 0.5773502691896258 0.5773502691896258 2.0943951023931953
  position 0 0 {_number(size * 1.7)}
}}
Background {{
  skyColor [
    0.75 0.83 0.9
  ]
}}
DirectionalLight {{
  ambientIntensity 1
  direction 0.3 0.2 -1
  intensity 2
}}
"""


def _walls(size):
    offset = (size + WALL_THICKNESS) / 2.0
    full = size + 2.0 * WALL_THICKNESS
    return [
        ('wall_east', Box(offset, 0.0, WALL_THICKNESS, full)),
        ('wall_west', Box(-offset, 0.0, WALL_THICKNESS, full)),
        ('wall_north', Box(0.0, offset, size, WALL_THICKNESS)),
        ('wall_south', Box(0.0, -offset, size, WALL_THICKNESS)),
    ]


def _robot(start):
    energy = _number(start.battery * BATTERY_CAPACITY)
    return f"""SwarmRobot {{
  translation {_number(start.x)} {_number(start.y)} 0
  rotation 0 0 1 {_number(start.yaw)}
  name "{start.name}"
  controller "<extern>"
  battery [
    {energy}, {_number(BATTERY_CAPACITY)}, 0
  ]
}}
"""


def _supervisor():
    return f"""Robot {{
  name "{SUPERVISOR_NAME}"
  controller "<extern>"
  supervisor TRUE
}}
"""


def render_world(scenario):
    size = scenario.arena.size
    floor_size = size + 2.0 * WALL_THICKNESS
    floor = Box(0.0, 0.0, floor_size, floor_size)
    parts = [_header(scenario), _static_box('floor', floor, 0.1, FLOOR_COLOUR, base=-0.1)]
    parts += [_static_box(name, box, WALL_HEIGHT, WALL_COLOUR) for name, box in _walls(size)]
    parts.append(_static_box('station', scenario.arena.station, STATION_HEIGHT, STATION_COLOUR))
    parts += [
        _static_box(f'obstacle_{index}', box, WALL_HEIGHT, OBSTACLE_COLOUR)
        for index, box in enumerate(scenario.obstacles, start=1)
    ]
    parts += [_robot(start) for start in scenario.starts]
    parts.append(_supervisor())
    return ''.join(parts)


def describe(scenario):
    target_x, target_y = scenario.arena.target
    station = scenario.arena.station
    return {
        'name': scenario.name,
        'arena': scenario.arena.name,
        'arena_size': scenario.arena.size,
        'robots': scenario.robots,
        'density': scenario.density,
        'actual_density': round(scenario.actual_density, 5),
        'algorithm': scenario.algorithm,
        'seed': scenario.seed,
        'attempts': scenario.attempts,
        'measured_layout': scenario.measured_layout,
        'reference_path_length': round(scenario.path_length, 3),
        'target': {'x': target_x, 'y': target_y, 'panel_width': station.width},
        'starts': [
            {'name': s.name, 'x': s.x, 'y': s.y, 'yaw': s.yaw, 'battery': s.battery}
            for s in scenario.starts
        ],
        'obstacles': [
            {'x': b.x, 'y': b.y, 'length': b.length, 'width': b.width, 'yaw': b.yaw}
            for b in scenario.obstacles
        ],
    }


def write_scenario(scenario, output_root, proto_path):
    directory = Path(output_root) / scenario.name
    directory.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(proto_path, directory / PROTO_NAME)
    (directory / WORLD_NAME).write_text(render_world(scenario), encoding='utf-8', newline='\n')
    metadata = yaml.safe_dump(describe(scenario), sort_keys=False)
    (directory / METADATA_NAME).write_text(metadata, encoding='utf-8', newline='\n')
    return directory


def load_layout(path):
    document = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    return [
        Box(
            float(entry['x']),
            float(entry['y']),
            float(entry['length']),
            float(entry['width']),
            math.remainder(float(entry.get('yaw', 0.0)), math.tau),
        )
        for entry in document['obstacles']
    ]
