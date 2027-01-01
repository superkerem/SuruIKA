from pathlib import Path

import yaml

from swarm_sim.scenario import ALGORITHMS, ARENAS, generate_scenario
from swarm_sim.world_writer import METADATA_NAME, PROTO_NAME, write_scenario

LAUNCH_ARGUMENTS = {
    'scenario': ('', 'Existing scenario directory; empty generates a new one'),
    'robots': ('1', 'Number of robots'),
    'density': ('0.1', 'Obstacle area ratio'),
    'algorithm': ('astar', 'Global planner', list(ALGORITHMS)),
    'seed': ('1', 'Scenario seed'),
    'arena': ('sim', 'Arena profile', sorted(ARENAS)),
    'output': ('/tmp/swarm_scenarios', 'Directory for generated scenarios'),
    'gui': ('true', 'Show the Webots window', ['true', 'false']),
    'mode': ('realtime', 'Webots execution mode', ['pause', 'realtime', 'fast']),
}


def resolve_scenario(options, share):
    if options['scenario']:
        return Path(options['scenario']).expanduser().resolve()
    scenario = generate_scenario(
        int(options['robots']),
        float(options['density']),
        options['algorithm'],
        int(options['seed']),
        options['arena'],
    )
    return write_scenario(scenario, options['output'], share / 'protos' / PROTO_NAME).resolve()


def load_metadata(directory):
    return yaml.safe_load((Path(directory) / METADATA_NAME).read_text(encoding='utf-8'))
