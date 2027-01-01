from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from swarm_sim.scenario_store import LAUNCH_ARGUMENTS, load_metadata, resolve_scenario

from launch import LaunchDescription

ROBOT_NODES = {
    'swarm_perception': 'perception_node',
    'swarm_coordination': 'coordination_node',
    'swarm_planning': 'planning_node',
    'swarm_mission': 'mission_node',
    'swarm_control': 'control_node',
}
PROFILES = {'sim': 'profile_sim.yaml', 'field': 'profile_twin.yaml'}


def declare_arguments():
    declarations = []
    for name, (default, description, *choices) in LAUNCH_ARGUMENTS.items():
        options = {'choices': choices[0]} if choices else {}
        declarations.append(
            DeclareLaunchArgument(name, default_value=default, description=description, **options)
        )
    declarations.append(
        DeclareLaunchArgument(
            'autostart',
            default_value='true',
            description='Start the mission with the demo operator',
            choices=['true', 'false'],
        )
    )
    return declarations


def robot_nodes(start, robot_id, parameter_files):
    identity = {
        'robot_id': robot_id,
        'initial_x': start['x'],
        'initial_y': start['y'],
        'initial_yaw': start['yaw'],
    }
    return [
        Node(
            package=package,
            executable=executable,
            name=executable,
            namespace=start['name'],
            output='screen',
            parameters=[*parameter_files, identity],
        )
        for package, executable in ROBOT_NODES.items()
    ]


def demo_operator(metadata, parameter_files):
    mission = {
        'robot_id': 0,
        'team_size': metadata['robots'],
        'algorithm': metadata['algorithm'],
        'target_x': float(metadata['target']['x']),
        'target_y': float(metadata['target']['y']),
    }
    return Node(
        package='swarm_mission',
        executable='demo_operator_node',
        output='screen',
        parameters=[*parameter_files, mission],
    )


def launch_swarm(context):
    names = [*LAUNCH_ARGUMENTS, 'autostart']
    options = {name: LaunchConfiguration(name).perform(context) for name in names}
    directory = resolve_scenario(options, Path(get_package_share_directory('swarm_sim')))
    metadata = load_metadata(directory)
    bringup = Path(get_package_share_directory('swarm_bringup'))
    parameter_files = [
        str(bringup / 'config' / 'swarm_params.yaml'),
        str(bringup / 'config' / PROFILES[metadata['arena']]),
    ]
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(bringup / 'launch' / 'simulation.launch.py')),
        launch_arguments={
            'scenario': str(directory),
            'gui': options['gui'],
            'mode': options['mode'],
        }.items(),
    )
    actions = [simulation]
    for robot_id, start in enumerate(metadata['starts'], start=1):
        actions += robot_nodes(start, robot_id, parameter_files)
    if options['autostart'] == 'true':
        actions.append(demo_operator(metadata, parameter_files))
    return actions


def generate_launch_description():
    return LaunchDescription([*declare_arguments(), OpaqueFunction(function=launch_swarm)])
