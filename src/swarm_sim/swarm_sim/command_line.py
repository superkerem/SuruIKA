import argparse
import sys
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from swarm_sim.scenario import ALGORITHMS, ARENAS, ScenarioError, generate_scenario
from swarm_sim.world_writer import PROTO_NAME, load_layout, write_scenario


def installed_proto():
    return Path(get_package_share_directory('swarm_sim')) / 'protos' / PROTO_NAME


def build_parser():
    parser = argparse.ArgumentParser(prog='generate_scenario')
    parser.add_argument('--robots', type=int, default=1)
    parser.add_argument('--density', type=float, default=0.1)
    parser.add_argument('--algorithm', choices=ALGORITHMS, default='astar')
    parser.add_argument('--seed', type=int, default=1)
    parser.add_argument('--arena', choices=sorted(ARENAS), default='sim')
    parser.add_argument('--layout', type=Path)
    parser.add_argument('--output', type=Path, default=Path('results/scenarios'))
    return parser


def main(arguments=None):
    options = build_parser().parse_args(arguments)
    try:
        layout = load_layout(options.layout) if options.layout else None
        scenario = generate_scenario(
            options.robots,
            options.density,
            options.algorithm,
            options.seed,
            options.arena,
            layout,
        )
    except ScenarioError as error:
        print(f'error: {error}', file=sys.stderr)
        return 1
    directory = write_scenario(scenario, options.output, installed_proto())
    print(
        f'{directory} obstacles={len(scenario.obstacles)} density={scenario.actual_density:.4f} '
        f'path={scenario.path_length:.2f}m attempts={scenario.attempts}'
    )
    return 0
