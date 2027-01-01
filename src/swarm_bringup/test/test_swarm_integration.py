import sys
import time
import unittest
from pathlib import Path

import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message
from std_srvs.srv import SetBool, Trigger
from swarm_common.node import build_qos, find_topic, load_contract
from swarm_common.types import EventKind, MissionPhase
from swarm_interfaces.srv import StartMission
from swarm_sim.scenario import generate_scenario
from swarm_sim.world_writer import PROTO_NAME, write_scenario

ROBOTS = 3
OUTPUT = Path('/tmp/swarm_integration')
WALL_CLOCK_LIMIT = 200.0
DISCOVERY_LIMIT = 60.0
STOP_DEADLINE = 1.0
TOPICS_WITHOUT_SUBSCRIBERS = ('/ground_station/station', '/ground_station/markers')
MIN_CONTROL_RATE = 10.0
TRAVEL_PHASES = (MissionPhase.NAVIGATING, MissionPhase.REPLANNING)


@pytest.mark.launch_test
def generate_test_description():
    scenario = generate_scenario(ROBOTS, 0.1, 'dstar_lite', 1, 'field')
    proto = Path(get_package_share_directory('swarm_sim')) / 'protos' / PROTO_NAME
    directory = write_scenario(scenario, OUTPUT, proto)
    launch_file = Path(get_package_share_directory('swarm_bringup')) / 'launch' / 'swarm.launch.py'
    swarm = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(launch_file)),
        launch_arguments={
            'scenario': str(directory),
            'webots': 'false',
            'rviz': 'false',
        }.items(),
    )
    world = ExecuteProcess(
        cmd=[sys.executable, str(Path(__file__).parent / 'kinematic_world.py'), str(directory)],
        output='screen',
    )
    return LaunchDescription([world, swarm, launch_testing.actions.ReadyToTest()])


class SwarmIntegrationTest(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('swarm_integration_test')
        cls.phases, cls.latest, cls.events, cls.commands = {}, {}, [], []
        for robot_id in range(1, ROBOTS + 1):
            cls.listen('mission_state', cls.remember_phase, robot_id)
        cls.listen('cmd_vel', lambda _, message: cls.commands.append(message), 1)
        cls.listen('/swarm/events', lambda _, message: cls.events.append(message))
        for name in ('/mission/status', '/ground_station/map', '/swarm/path', '/swarm/leader'):
            cls.listen(name, lambda _, message, name=name: cls.latest.update({name: message}))
        cls.start = cls.node.create_client(StartMission, '/ground_station/start')
        cls.stop = cls.node.create_client(SetBool, '/ground_station/stop')
        cls.reset = cls.node.create_client(Trigger, '/ground_station/reset')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def listen(cls, name, callback, robot_id=0):
        entry = find_topic(name)
        topic = f'/robot_{robot_id}/{name}' if robot_id else name
        cls.node.create_subscription(
            get_message(entry['type']),
            topic,
            lambda message: callback(robot_id, message),
            build_qos(entry),
        )

    @classmethod
    def remember_phase(cls, robot_id, message):
        cls.phases[robot_id] = MissionPhase(message.value)

    def spin_until(self, condition, description, limit=WALL_CLOCK_LIMIT):
        deadline = time.monotonic() + limit
        while not condition():
            self.assertLess(time.monotonic(), deadline, f'timeout: {description} {self.phases}')
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def spin_for(self, duration):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def call(self, client, request):
        self.assertTrue(client.wait_for_service(timeout_sec=30.0))
        future = client.call_async(request)
        self.spin_until(future.done, client.srv_name, 10.0)
        return future.result()

    def start_mission(self, x=2.65, algorithm='dstar_lite'):
        request = StartMission.Request(algorithm=algorithm)
        request.position.x = x
        return self.call(self.start, request)

    def all_in(self, *phases):
        return len(self.phases) == ROBOTS and all(p in phases for p in self.phases.values())

    def status_is(self, phase):
        status = self.latest.get('/mission/status')
        return status is not None and status.phase.value == phase

    def team_is_reported(self):
        status = self.latest.get('/mission/status')
        return status is not None and status.total_robots == ROBOTS

    def test_1_every_topic_matches_the_contract(self):
        self.spin_until(lambda: self.all_in(MissionPhase.IDLE), 'nodes ready', 60.0)
        contract = load_contract()
        topics = {name: (name, entry) for name, entry in contract['shared_topics'].items()}
        for robot_id in range(1, ROBOTS + 1):
            for name, entry in {**contract['robot_topics'], **contract['internal_topics']}.items():
                topics[f'/robot_{robot_id}/{name}'] = (name, entry)
        deadline = time.monotonic() + DISCOVERY_LIMIT
        while self.unconnected(topics) and time.monotonic() < deadline:
            self.spin_for(0.2)
        self.assertEqual(self.unconnected(topics), [])
        for topic, (_, entry) in topics.items():
            with self.subTest(topic=topic):
                self.check_endpoints(topic, entry)

    def unconnected(self, topics):
        return [topic for topic in topics if not self.is_connected(topic)]

    def is_connected(self, topic):
        heard = topic in TOPICS_WITHOUT_SUBSCRIBERS or self.node.count_subscribers(topic) > 0
        return heard and self.node.count_publishers(topic) > 0

    def check_endpoints(self, topic, entry):
        publishers = self.node.get_publishers_info_by_topic(topic)
        subscriptions = self.node.get_subscriptions_info_by_topic(topic)
        for endpoint in [*publishers, *subscriptions]:
            profile = endpoint.qos_profile
            self.assertEqual(endpoint.topic_type, entry['type'])
            self.assertEqual(
                profile.reliability, ReliabilityPolicy[entry['reliability'].upper()]
            )
            self.assertEqual(profile.durability, DurabilityPolicy[entry['durability'].upper()])

    def test_2_invalid_start_is_refused(self):
        self.assertFalse(self.start_mission(x=30.0).accepted)
        self.assertFalse(self.start_mission(algorithm='rrt').accepted)
        self.assertTrue(self.all_in(MissionPhase.IDLE))

    def test_3_mission_survives_an_emergency_stop(self):
        self.spin_until(self.team_is_reported, 'complete team', 10.0)
        self.assertTrue(self.start_mission().accepted)
        self.spin_until(lambda: self.all_in(*TRAVEL_PHASES), 'navigation', 20.0)
        self.assertIn(self.latest['/swarm/leader'].leader_id, self.phases)
        self.spin_for(3.0)
        self.assertTrue(self.latest['/swarm/path'].poses)
        self.assertFalse(self.start_mission().accepted)

        self.assertTrue(self.call(self.stop, SetBool.Request(data=True)).success)
        requested = time.monotonic()
        self.spin_until(lambda: self.all_in(MissionPhase.EMERGENCY_STOP), 'stop', 5.0)
        self.assertLess(time.monotonic() - requested, STOP_DEADLINE)
        self.spin_until(lambda: self.status_is(MissionPhase.EMERGENCY_STOP), 'status', 5.0)
        self.spin_for(0.5)
        self.assertEqual(self.commands[-1].linear.x, 0.0)
        self.assertTrue(self.call(self.stop, SetBool.Request(data=False)).success)

        self.commands.clear()
        self.spin_for(3.0)
        self.assertGreater(len(self.commands) / 3.0, MIN_CONTROL_RATE)
        self.spin_until(lambda: self.all_in(MissionPhase.COMPLETED), 'completion')
        self.spin_until(lambda: self.status_is(MissionPhase.COMPLETED), 'final status', 5.0)
        status = self.latest['/mission/status']
        self.assertEqual((status.completed_robots, status.remaining_robots), (ROBOTS, 0))
        self.assertGreater(sum(self.latest['/ground_station/map'].data), 0)
        kinds = {event.type for event in self.events}
        expected = {EventKind.LEADER_ELECTED, EventKind.PATH_PLANNED, EventKind.ARRIVAL_CONFIRMED}
        self.assertLessEqual(expected, kinds)

    def test_4_reset_prepares_a_second_mission(self):
        previous_epoch = self.latest['/swarm/leader'].epoch
        self.assertFalse(self.start_mission().accepted)
        self.assertTrue(self.call(self.reset, Trigger.Request()).success)
        self.spin_until(lambda: self.all_in(MissionPhase.IDLE), 'idle after reset', 10.0)
        self.spin_until(lambda: not self.latest['/swarm/path'].poses, 'cleared route', 5.0)
        self.spin_until(lambda: self.status_is(MissionPhase.IDLE), 'idle status', 5.0)
        self.spin_until(self.team_is_reported, 'complete team', 5.0)
        self.assertTrue(self.start_mission(algorithm='astar').accepted)
        self.spin_until(lambda: self.all_in(*TRAVEL_PHASES), 'second navigation', 20.0)
        self.assertGreater(self.latest['/swarm/leader'].epoch, previous_epoch)


@launch_testing.post_shutdown_test()
class ShutdownTest(unittest.TestCase):

    def test_nodes_did_not_crash(self, proc_output):
        for output in proc_output:
            self.assertNotIn(b'Traceback', output.text)
