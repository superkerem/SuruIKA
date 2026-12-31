from pathlib import Path

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from swarm_sim.scenario import ALGORITHMS, ARENAS, generate_scenario
from swarm_sim.world_writer import (
    METADATA_NAME,
    PROTO_NAME,
    SUPERVISOR_NAME,
    WORLD_NAME,
    write_scenario,
)
from webots_ros2_driver.utils import controller_ip_address, controller_protocol
from webots_ros2_driver.webots_launcher import WebotsLauncher

WEBOTS_PORT = '1234'
ARGUMENTS = {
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


def declare_arguments():
    declarations = []
    for name, (default, description, *choices) in ARGUMENTS.items():
        options = {'choices': choices[0]} if choices else {}
        declarations.append(
            DeclareLaunchArgument(name, default_value=default, description=description, **options)
        )
    return declarations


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


def controller_url(robot_name):
    protocol = controller_protocol()
    host = f'{controller_ip_address()}:' if protocol == 'tcp' else ''
    return f'{protocol}://{host}{WEBOTS_PORT}/{robot_name}'


def connect_driver(name, description):
    driver_prefix = get_package_prefix('webots_ros2_driver')
    return Node(
        package='webots_ros2_driver',
        executable='driver',
        namespace=name,
        output='screen',
        parameters=[
            {
                'robot_description': str(description),
                'use_sim_time': True,
                'set_robot_state_publisher': False,
            }
        ],
        additional_env={
            'WEBOTS_CONTROLLER_URL': controller_url(name),
            'WEBOTS_HOME': driver_prefix,
        },
    )


def launch_simulation(context):
    options = {name: LaunchConfiguration(name).perform(context) for name in ARGUMENTS}
    share = Path(get_package_share_directory('swarm_sim'))
    directory = resolve_scenario(options, share)
    metadata = yaml.safe_load((directory / METADATA_NAME).read_text(encoding='utf-8'))

    webots = WebotsLauncher(
        world=str(directory / WORLD_NAME),
        gui=options['gui'],
        mode=options['mode'],
        port=WEBOTS_PORT,
    )
    supervisor = connect_driver(SUPERVISOR_NAME, share / 'urdf' / 'simulation_supervisor.urdf')
    drivers = [
        connect_driver(start['name'], share / 'urdf' / 'swarm_robot.urdf')
        for start in metadata['starts']
    ]
    stop_with_webots = RegisterEventHandler(
        OnProcessExit(target_action=webots, on_exit=[EmitEvent(event=Shutdown())])
    )
    return [webots, supervisor, *drivers, stop_with_webots]


def generate_launch_description():
    return LaunchDescription([*declare_arguments(), OpaqueFunction(function=launch_simulation)])
