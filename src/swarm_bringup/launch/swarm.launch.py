import re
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
SWITCH = ['true', 'false']
SWARM_ARGUMENTS = {
    'rviz': ('true', 'Show the map and the mission panel', SWITCH),
    'autostart': ('false', 'Start the mission without the panel', SWITCH),
    'ground_station': ('true', 'Run the ground station', SWITCH),
    'webots': ('true', 'Run Webots and its drivers', SWITCH),
}
VIEW_HEIGHT = 760.0
PROFILES = {'sim': 'profile_sim.yaml', 'field': 'profile_twin.yaml'}


def declare_arguments():
    declarations = []
    arguments = {**LAUNCH_ARGUMENTS, **SWARM_ARGUMENTS}
    for name, (default, description, *choices) in arguments.items():
        options = {'choices': choices[0]} if choices else {}
        declarations.append(
            DeclareLaunchArgument(name, default_value=default, description=description, **options)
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


def ground_station(metadata, parameter_files, autostart):
    site = {
        'robot_id': 0,
        'station_x': float(metadata['target']['x']),
        'station_y': float(metadata['target']['y']),
    }
    mission = {
        'team_size': metadata['robots'],
        'algorithm': metadata['algorithm'],
        'autostart': autostart,
    }
    return [
        Node(
            package='swarm_ground_station',
            executable='ground_station_node',
            output='screen',
            parameters=[*parameter_files, site, mission],
        ),
        Node(
            package='swarm_ground_station',
            executable='display_node',
            output='screen',
            parameters=[*parameter_files, site],
        ),
    ]


def rviz(directory, arena_size):
    template = Path(get_package_share_directory('swarm_ground_station')) / 'rviz' / 'swarm.rviz'
    scale = VIEW_HEIGHT / arena_size
    text = re.sub(r'Scale: \S+', f'Scale: {scale:.1f}', template.read_text(encoding='utf-8'))
    text = re.sub(r'Plane Cell Count: \S+', f'Plane Cell Count: {round(arena_size)}', text)
    configuration = directory / 'swarm.rviz'
    configuration.write_text(text, encoding='utf-8')
    return Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', str(configuration)],
        parameters=[{'use_sim_time': True}],
    )


def launch_swarm(context):
    names = [*LAUNCH_ARGUMENTS, *SWARM_ARGUMENTS]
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
    actions = [simulation] if options['webots'] == 'true' else []
    for robot_id, start in enumerate(metadata['starts'], start=1):
        actions += robot_nodes(start, robot_id, parameter_files)
    if options['ground_station'] == 'true':
        actions += ground_station(metadata, parameter_files, options['autostart'] == 'true')
    if options['rviz'] == 'true':
        actions.append(rviz(directory, metadata['arena_size']))
    return actions


def generate_launch_description():
    return LaunchDescription([*declare_arguments(), OpaqueFunction(function=launch_swarm)])
