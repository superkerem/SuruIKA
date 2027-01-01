import importlib
from pathlib import Path

import pytest
import rclpy

CONFIG_DIR = Path(__file__).parents[1] / 'config'
NODES = {
    'swarm_perception.perception_node': 'PerceptionNode',
    'swarm_coordination.coordination_node': 'CoordinationNode',
    'swarm_planning.planning_node': 'PlanningNode',
    'swarm_mission.mission_node': 'MissionNode',
    'swarm_control.control_node': 'ControlNode',
}
IDENTITY = {'robot_id': 2, 'initial_x': -8.0, 'initial_y': 1.0, 'initial_yaw': 0.1}


def start_context(profile):
    arguments = ['--ros-args', '-r', '__ns:=/robot_2']
    for name in ('swarm_params.yaml', f'profile_{profile}.yaml'):
        arguments += ['--params-file', str(CONFIG_DIR / name)]
    for name, value in IDENTITY.items():
        arguments += ['-p', f'{name}:={value}']
    rclpy.init(args=arguments)


@pytest.mark.parametrize('profile', ['sim', 'twin', 'field'])
@pytest.mark.parametrize('module', NODES)
def test_node_reads_every_parameter_from_files(module, profile):
    start_context(profile)
    try:
        node = getattr(importlib.import_module(module), NODES[module])()
        assert node.get_namespace() == '/robot_2'
        assert node.robot_id == 2
        assert node.get_parameter('use_sim_time').value is (profile != 'field')
        node.destroy_node()
    finally:
        rclpy.try_shutdown()
