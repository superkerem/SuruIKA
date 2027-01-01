import math
import time
import unittest
from pathlib import Path

import launch_testing.actions
import pytest
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState, Imu, LaserScan
from std_msgs.msg import Bool

from launch import LaunchDescription

ARENA = 'field'
SEED = 1
OUTPUT = Path('/tmp/swarm_scenarios')
SCENARIO = OUTPUT / f'{ARENA}_n1_rho000_astar_seed{SEED}' / 'scenario.yaml'
HALF_BODY_LENGTH = 0.1
CRUISE_SPEED = 0.3
WALL_CLOCK_LIMIT = 150.0
TOPICS = {
    'scan': LaserScan,
    'imu': Imu,
    'wheel/odom': Odometry,
    'contact': Bool,
    'battery': BatteryState,
}


@pytest.mark.launch_test
def generate_test_description():
    launch_file = Path(get_package_share_directory('swarm_bringup')) / 'launch' / 'simulation.launch.py'
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(launch_file)),
        launch_arguments={
            'robots': '1',
            'density': '0.0',
            'arena': ARENA,
            'seed': str(SEED),
            'output': str(OUTPUT),
            'gui': 'false',
        }.items(),
    )
    return LaunchDescription([simulation, launch_testing.actions.ReadyToTest()])


def yaw_of(quaternion):
    return 2.0 * math.atan2(quaternion.z, quaternion.w)


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class SingleRobotTest(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('single_robot_test')
        self.messages = {name: [] for name in TOPICS}
        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
        for name, kind in TOPICS.items():
            self.node.create_subscription(kind, f'/robot_1/{name}', self.messages[name].append, qos)
        self.command = Twist()
        self.commanding = True
        publisher = self.node.create_publisher(Twist, '/robot_1/cmd_vel', qos)
        self.node.create_timer(0.05, lambda: self.commanding and publisher.publish(self.command))

    def tearDown(self):
        self.node.destroy_node()

    def latest(self, name):
        return self.messages[name][-1]

    def spin_until(self, condition, description):
        deadline = time.monotonic() + WALL_CLOCK_LIMIT
        while not condition():
            self.assertLess(time.monotonic(), deadline, f'timeout: {description}')
            rclpy.spin_once(self.node, timeout_sec=0.1)

    def wait_simulated(self, duration):
        target = seconds(self.latest('wheel/odom').header.stamp) + duration
        self.spin_until(
            lambda: seconds(self.latest('wheel/odom').header.stamp) >= target, 'simulated time'
        )

    def drive(self, linear, angular):
        self.command = Twist()
        self.command.linear.x = linear
        self.command.angular.z = angular

    def estimated_position(self, start):
        pose = self.latest('wheel/odom').pose.pose.position
        cosine, sine = math.cos(start['yaw']), math.sin(start['yaw'])
        return start['x'] + cosine * pose.x - sine * pose.y, start['y'] + sine * pose.x + cosine * pose.y

    def test_robot_reaches_station(self):
        self.spin_until(lambda: all(self.messages.values()), 'all sensor topics')
        scenario = yaml.safe_load(SCENARIO.read_text(encoding='utf-8'))
        start, target = scenario['starts'][0], scenario['target']

        self.check_sensor_streams(start)
        self.check_turn_towards(start, target)
        self.check_drive_to_contact(start, target)
        self.check_watchdog(start)

    def check_sensor_streams(self, start):
        self.wait_simulated(2.0)
        stamps = [seconds(message.header.stamp) for message in self.messages['scan']][-20:]
        self.assertAlmostEqual((stamps[-1] - stamps[0]) / (len(stamps) - 1), 0.05, delta=0.01)
        scan = self.latest('scan')
        self.assertEqual(len(scan.ranges), 5)
        self.assertAlmostEqual(math.degrees(scan.angle_min), -60.0, places=3)
        self.assertAlmostEqual(math.degrees(scan.angle_increment), 30.0, places=3)
        self.assertAlmostEqual(self.latest('battery').percentage, start['battery'], delta=0.01)
        self.assertAlmostEqual(yaw_of(self.latest('imu').orientation), start['yaw'], delta=0.01)
        self.assertFalse(self.latest('contact').data)

    def check_turn_towards(self, start, target):
        bearing = math.atan2(target['y'] - start['y'], target['x'] - start['x'])

        def error():
            return bearing - yaw_of(self.latest('imu').orientation)

        def aligned():
            self.drive(0.0, max(-0.6, min(0.6, 2.0 * error())))
            return abs(error()) < 0.005

        self.spin_until(aligned, 'turn towards station')
        self.drive(0.0, 0.0)
        self.wait_simulated(0.5)
        wheel_yaw = start['yaw'] + yaw_of(self.latest('wheel/odom').pose.pose.orientation)
        self.assertAlmostEqual(wheel_yaw, yaw_of(self.latest('imu').orientation), delta=0.01)

    def check_drive_to_contact(self, start, target):
        self.drive(CRUISE_SPEED, 0.0)
        self.wait_simulated(2.0)
        self.assertAlmostEqual(
            self.latest('wheel/odom').twist.twist.linear.x, CRUISE_SPEED, delta=0.01
        )

        self.spin_until(lambda: self.latest('scan').ranges[2] < 1.0, 'station in front of robot')
        yaw = yaw_of(self.latest('imu').orientation)
        x, _ = self.estimated_position(start)
        expected_range = (target['x'] - x) / math.cos(yaw) - HALF_BODY_LENGTH
        self.assertAlmostEqual(self.latest('scan').ranges[2], expected_range, delta=0.06)

        self.spin_until(lambda: self.latest('contact').data, 'bumper contact')
        x, y = self.estimated_position(start)
        nose = x + HALF_BODY_LENGTH * math.cos(yaw_of(self.latest('imu').orientation))
        print(f'nose={nose:.3f} station={target["x"]:.3f} lateral={y - target["y"]:.3f}')
        self.assertAlmostEqual(nose, target['x'], delta=0.06)
        self.assertAlmostEqual(y, target['y'], delta=0.10)

    def check_watchdog(self, start):
        self.drive(-0.2, 0.0)
        self.wait_simulated(1.0)
        self.assertAlmostEqual(self.latest('wheel/odom').twist.twist.linear.x, -0.2, delta=0.01)
        self.commanding = False
        self.wait_simulated(1.0)
        self.assertAlmostEqual(self.latest('wheel/odom').twist.twist.linear.x, 0.0, delta=0.001)
        self.assertFalse(self.latest('contact').data)
