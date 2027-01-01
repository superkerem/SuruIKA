from pathlib import Path

import pytest
import rclpy
import yaml

CONFIG_DIR = Path(__file__).parents[1] / 'config'

SPECIFIED_VALUES = {
    'T_h': 0.5,
    'T_d': 2.0,
    'T_ok': 0.5,
    'battery_weight': 0.4,
    'distance_weight': 0.6,
    'formation.distance': 1.0,
    'formation.angle_deg': 35.0,
    'formation.column_corridor_width': 1.2,
    'gs_heartbeat_timeout': 5.0,
    'control_rate_hz': 20.0,
    'ekf_rate_hz': 20.0,
    'map_rate_hz': 5.0,
    'lookahead_distance': 0.6,
    'grid_resolution': 0.1,
    'inflation_radius': 0.25,
    'path_deviation_threshold': 1.0,
    'apf_d0_obstacle': 0.6,
    'apf_d0_robot': 0.5,
    'approach_distance_sim': 2.0,
    'approach_distance_field': 1.0,
    'final_approach_speed': 0.1,
    'final_approach_timeout': 20.0,
    'local_min_stuck_timeout': 5.0,
    'disable_stuck_timeout': 10.0,
    'emergency_brake_distance': 0.15,
    'max_speed_sim': 0.5,
    'max_speed_field': 0.3,
    'arena_size_sim': 20.0,
    'arena_size_field': 6.0,
    'run_timeout': 300.0,
}


def flatten(tree, prefix=''):
    values = {}
    for key, value in tree.items():
        if isinstance(value, dict):
            values.update(flatten(value, f'{prefix}{key}.'))
        else:
            values[f'{prefix}{key}'] = value
    return values


def load_file(name):
    document = yaml.safe_load((CONFIG_DIR / name).read_text(encoding='utf-8'))
    assert list(document) == ['/**']
    return flatten(document['/**']['ros__parameters'])


def load_through_node(profile_file):
    context = rclpy.Context()
    rclpy.init(context=context)
    node = rclpy.create_node(
        'parameter_probe',
        namespace='robot_7',
        context=context,
        automatically_declare_parameters_from_overrides=True,
        cli_args=[
            '--ros-args',
            '--params-file',
            str(CONFIG_DIR / 'swarm_params.yaml'),
            '--params-file',
            str(CONFIG_DIR / f'profile_{profile_file}.yaml'),
        ],
    )
    values = {name: parameter.value for name, parameter in node.get_parameters_by_prefix('').items()}
    node.destroy_node()
    rclpy.shutdown(context=context)
    return values


def test_specified_values_are_unchanged():
    values = load_file('swarm_params.yaml')
    assert {name: values[name] for name in SPECIFIED_VALUES} == SPECIFIED_VALUES


def test_every_numeric_parameter_is_a_double():
    values = load_file('swarm_params.yaml').values()
    assert {type(value) for value in values} == {float, bool, str}


def test_final_approach_fits_into_timeout():
    values = load_file('swarm_params.yaml')
    slow = values['motion.approach_slow_distance']
    for profile in ('sim', 'field'):
        cruise = values[f'approach_distance_{profile}'] - slow
        duration = cruise / values['motion.approach_cruise_speed']
        duration += slow / values['final_approach_speed']
        assert duration < values['final_approach_timeout']


@pytest.mark.parametrize(
    ('profile_file', 'profile', 'use_sim_time'),
    [('sim', 'sim', True), ('field', 'field', False), ('twin', 'field', True)],
)
def test_namespaced_node_receives_profile(profile_file, profile, use_sim_time):
    values = load_through_node(profile_file)
    assert values['profile'] == profile
    assert values['use_sim_time'] is use_sim_time
    assert {name: values[name] for name in SPECIFIED_VALUES} == SPECIFIED_VALUES
    assert f'max_speed_{profile}' in values
    assert f'approach_distance_{profile}' in values
    assert f'arena_size_{profile}' in values


def test_detection_and_election_meet_deadlines():
    values = load_file('swarm_params.yaml')
    detection = values['T_d'] + values['T_h']
    assert values['T_d'] == 4 * values['T_h']
    assert detection < 3.0
    assert detection + 2 * values['T_ok'] <= 5.0


def test_priority_weights_sum_to_one():
    values = load_file('swarm_params.yaml')
    assert values['battery_weight'] + values['distance_weight'] == pytest.approx(1.0)
