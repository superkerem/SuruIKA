import time
import unittest
from pathlib import Path

import launch_testing.actions
import pytest
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from rclpy.node import Node
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import Bool, Header
from swarm_common.node import build_qos, find_topic, seconds_from
from swarm_common.types import EventKind, MissionPhase
from swarm_interfaces.msg import MissionTarget

from launch import LaunchDescription

ROBOTS = 3
SEED = 1
OUTPUT = Path('/tmp/swarm_scenarios')
SCENARIO = OUTPUT / f'field_n{ROBOTS}_rho100_dstar_lite_seed{SEED}' / 'scenario.yaml'
WALL_CLOCK_LIMIT = 240.0
STOP_DEADLINE = 1.0
STANDSTILL_SPEED = 0.01


@pytest.mark.launch_test
def generate_test_description():
    launch_file = Path(get_package_share_directory('swarm_bringup')) / 'launch' / 'swarm.launch.py'
    swarm = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(launch_file)),
        launch_arguments={
            'robots': str(ROBOTS),
            'density': '0.1',
            'arena': 'field',
            'algorithm': 'dstar_lite',
            'seed': str(SEED),
            'output': str(OUTPUT),
            'gui': 'false',
            'rviz': 'false',
            'ground_station': 'false',
        }.items(),
    )
    return LaunchDescription([swarm, launch_testing.actions.ReadyToTest()])


class SwarmMissionTest(unittest.TestCase):

    def setUp(self):
        rclpy.init()
        self.node = Node('swarm_mission_test')
        self.phases = {}
        self.speeds = {}
        self.events = []
        self.sending_heartbeat = True
        self.time = 0.0
        for robot_id in range(1, ROBOTS + 1):
            self.listen('mission_state', self.remember_phase, robot_id)
            self.listen('wheel/odom', self.remember_speed, robot_id)
        self.listen('/swarm/events', lambda _, message: self.events.append(message))
        self.target = self.publisher('/mission/target')
        self.stop = self.publisher('/mission/stop')
        self.ground = self.publisher('/ground_station/heartbeat')
        self.node.create_timer(0.5, self.send_heartbeat)

    def tearDown(self):
        self.node.destroy_node()
        rclpy.shutdown()

    def listen(self, name, callback, robot_id=0):
        entry = find_topic(name)
        topic = f'/robot_{robot_id}/{name}' if robot_id else name
        self.node.create_subscription(
            get_message(entry['type']),
            topic,
            lambda message: callback(robot_id, message),
            build_qos(entry),
        )

    def publisher(self, name):
        entry = find_topic(name)
        return self.node.create_publisher(get_message(entry['type']), name, build_qos(entry))

    def remember_phase(self, robot_id, message):
        self.phases[robot_id] = MissionPhase(message.value)

    def remember_speed(self, robot_id, message):
        self.speeds[robot_id] = abs(message.twist.twist.linear.x)
        self.time = max(self.time, seconds_from(message.header.stamp))

    def send_heartbeat(self):
        if self.sending_heartbeat:
            self.ground.publish(Header())

    def spin_until(self, condition, description):
        deadline = time.monotonic() + WALL_CLOCK_LIMIT
        while not condition():
            self.assertLess(time.monotonic(), deadline, f'timeout: {description} {self.phases}')
            rclpy.spin_once(self.node, timeout_sec=0.1)

    def all_in(self, *phases):
        return len(self.phases) == ROBOTS and all(p in phases for p in self.phases.values())

    def standing_still(self):
        return self.all_in(MissionPhase.EMERGENCY_STOP) and all(
            speed < STANDSTILL_SPEED for speed in self.speeds.values()
        )

    def drive_for(self, duration):
        self.spin_until(
            lambda: self.all_in(MissionPhase.NAVIGATING, MissionPhase.REPLANNING), 'navigation'
        )
        resumed = self.time
        self.spin_until(lambda: self.time >= resumed + duration, 'driving')
        self.assertGreater(max(self.speeds.values()), STANDSTILL_SPEED)

    def start_mission(self):
        scenario = yaml.safe_load(SCENARIO.read_text(encoding='utf-8'))
        message = MissionTarget(mission_id=1, approach_distance=1.0, algorithm='dstar_lite')
        message.position.x = float(scenario['target']['x'])
        message.position.y = float(scenario['target']['y'])
        self.target.publish(message)

    def test_mission_with_interruptions(self):
        self.spin_until(lambda: self.all_in(MissionPhase.IDLE), 'nodes ready')
        self.start_mission()
        self.drive_for(5.0)
        self.check_operator_stop()
        self.drive_for(2.0)
        self.check_silent_ground_station()
        self.spin_until(lambda: self.all_in(MissionPhase.COMPLETED), 'mission completion')
        self.spin_until(
            lambda: self.confirmed_arrivals() == set(range(1, ROBOTS + 1)), 'arrival events'
        )
        print(f'all robots completed at {self.time:.1f}s')

    def confirmed_arrivals(self):
        arrivals = [e for e in self.events if e.type == EventKind.ARRIVAL_CONFIRMED]
        return {event.reporter_id for event in arrivals}

    def check_operator_stop(self):
        requested = self.time
        self.stop.publish(Bool(data=True))
        self.spin_until(self.standing_still, 'operator stop')
        print(f'operator stop latency {self.time - requested:.2f}s')
        self.assertLessEqual(self.time - requested, STOP_DEADLINE)
        self.stop.publish(Bool(data=False))

    def check_silent_ground_station(self):
        self.sending_heartbeat = False
        silenced = self.time
        self.spin_until(self.standing_still, 'ground station silence')
        print(f'stopped {self.time - silenced:.2f}s after the ground station went silent')
        self.assertGreater(self.time - silenced, 4.0)
        self.assertLessEqual(self.time - silenced, 5.0 + STOP_DEADLINE)
        self.sending_heartbeat = True
