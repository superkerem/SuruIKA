import os
import time
from pathlib import Path

import pytest
import rclpy
import yaml
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message

CONTRACT_PATH = Path(__file__).parents[1] / 'config' / 'topic_contract.yaml'
CONTRACT = yaml.safe_load(CONTRACT_PATH.read_text(encoding='utf-8'))

EXPECTED_SHARED_QOS = {
    '/mission/target': ('reliable', 'transient_local'),
    '/mission/stop': ('reliable', 'transient_local'),
    '/mission/status': ('reliable', 'volatile'),
    '/mission/reset': ('reliable', 'volatile'),
    '/ground_station/station': ('reliable', 'transient_local'),
    '/ground_station/map': ('reliable', 'transient_local'),
    '/ground_station/markers': ('reliable', 'volatile'),
    '/ground_station/heartbeat': ('best_effort', 'volatile'),
    '/swarm/heartbeat': ('best_effort', 'volatile'),
    '/swarm/leader': ('reliable', 'transient_local'),
    '/swarm/election': ('reliable', 'volatile'),
    '/swarm/path': ('reliable', 'transient_local'),
    '/swarm/map_updates': ('reliable', 'volatile'),
    '/swarm/events': ('reliable', 'volatile'),
}
EXPECTED_ROBOT_TOPICS = {'cmd_vel', 'odom', 'scan', 'imu', 'wheel/odom', 'contact', 'battery'}
EXPECTED_INTERNAL_TOPICS = {
    'mission_state',
    'formation_target',
    'formation_lag',
    'approach_target',
    'planning_active',
    'stall_time',
}

ALL_TOPICS = {
    **CONTRACT['shared_topics'],
    **{f'/robot_1/{name}': spec for name, spec in CONTRACT['robot_topics'].items()},
    **{f'/robot_1/{name}': spec for name, spec in CONTRACT['internal_topics'].items()},
}
LATCHED_TOPICS = [
    name for name, spec in ALL_TOPICS.items() if spec['durability'] == 'transient_local'
]
DELIVERY_TIMEOUT = 10.0


def build_qos(spec):
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=spec['depth'],
        reliability=ReliabilityPolicy[spec['reliability'].upper()],
        durability=DurabilityPolicy[spec['durability'].upper()],
    )


@pytest.fixture
def graph():
    context = rclpy.Context()
    rclpy.init(context=context, domain_id=int(os.environ.get('ROS_DOMAIN_ID', '37')))
    sender = rclpy.create_node('contract_sender', context=context)
    receiver = rclpy.create_node('contract_receiver', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(sender)
    executor.add_node(receiver)
    yield sender, receiver, executor
    executor.shutdown()
    sender.destroy_node()
    receiver.destroy_node()
    rclpy.shutdown(context=context)


def spin_until(executor, condition):
    deadline = time.monotonic() + DELIVERY_TIMEOUT
    while time.monotonic() < deadline:
        if condition():
            return True
        executor.spin_once(timeout_sec=0.05)
    return condition()


def test_shared_topic_qos_matches_specification():
    actual = {
        name: (spec['reliability'], spec['durability'])
        for name, spec in CONTRACT['shared_topics'].items()
    }
    assert actual == EXPECTED_SHARED_QOS


def test_robot_topics_are_best_effort():
    assert set(CONTRACT['robot_topics']) == EXPECTED_ROBOT_TOPICS
    assert {spec['reliability'] for spec in CONTRACT['robot_topics'].values()} == {'best_effort'}
    assert {spec['durability'] for spec in CONTRACT['robot_topics'].values()} == {'volatile'}


def test_internal_topics_are_reliable():
    assert set(CONTRACT['internal_topics']) == EXPECTED_INTERNAL_TOPICS
    assert {spec['reliability'] for spec in CONTRACT['internal_topics'].values()} == {'reliable'}


@pytest.mark.parametrize('name', ALL_TOPICS)
def test_message_is_delivered(graph, name):
    sender, receiver, executor = graph
    spec = ALL_TOPICS[name]
    message_type = get_message(spec['type'])
    received = []
    receiver.create_subscription(message_type, name, received.append, build_qos(spec))
    publisher = sender.create_publisher(message_type, name, build_qos(spec))
    assert spin_until(executor, lambda: publisher.get_subscription_count() == 1)

    def publish_until_received():
        if not received:
            publisher.publish(message_type())
        return bool(received)

    assert spin_until(executor, publish_until_received)
    assert isinstance(received[0], message_type)


@pytest.mark.parametrize('name', LATCHED_TOPICS)
def test_late_joiner_receives_latched_message(graph, name):
    sender, receiver, executor = graph
    spec = ALL_TOPICS[name]
    message_type = get_message(spec['type'])
    sender.create_publisher(message_type, name, build_qos(spec)).publish(message_type())
    received = []
    receiver.create_subscription(message_type, name, received.append, build_qos(spec))
    assert spin_until(executor, lambda: len(received) == 1)
