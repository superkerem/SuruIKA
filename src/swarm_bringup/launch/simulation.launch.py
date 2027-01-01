from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from swarm_sim.scenario_store import LAUNCH_ARGUMENTS, load_metadata, resolve_scenario
from swarm_sim.world_writer import SUPERVISOR_NAME, WORLD_NAME
from webots_ros2_driver.utils import controller_ip_address, controller_protocol
from webots_ros2_driver.webots_launcher import WebotsLauncher

from launch import LaunchDescription

WEBOTS_PORT = '1234'


def declare_arguments():
    declarations = []
    for name, (default, description, *choices) in LAUNCH_ARGUMENTS.items():
        options = {'choices': choices[0]} if choices else {}
        declarations.append(
            DeclareLaunchArgument(name, default_value=default, description=description, **options)
        )
    return declarations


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
    options = {name: LaunchConfiguration(name).perform(context) for name in LAUNCH_ARGUMENTS}
    share = Path(get_package_share_directory('swarm_sim'))
    directory = resolve_scenario(options, share)
    metadata = load_metadata(directory)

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
