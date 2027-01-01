import math
import sys
from dataclasses import dataclass, field

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import BatteryState, Imu, LaserScan
from std_msgs.msg import Bool
from swarm_common.angles import wrap_angle
from swarm_common.node import build_qos, find_topic, message_from_pose
from swarm_common.types import Pose2D
from swarm_sim.geometry import Box
from swarm_sim.scenario_store import load_metadata

TIME_STEP = 0.025
STEPS_PER_SAMPLE = 2
STEPS_PER_BATTERY_REPORT = 40
COMMAND_TIMEOUT = 0.3
SENSOR_RANGE = 4.0
SENSOR_OFFSET = 0.1
HALF_BODY_LENGTH = 0.1
BEAM_ANGLES = [math.radians(degrees) for degrees in (-60, -30, 0, 30, 60)]
STATION_THICKNESS = 0.1


@dataclass
class SimulatedRobot:
    start: Pose2D
    battery: float
    pose: Pose2D
    wheel: Pose2D = field(default_factory=lambda: Pose2D(0.0, 0.0))
    command: Twist = field(default_factory=Twist)
    command_time: float = -math.inf
    touching: bool = False


def edges_of(box):
    corners = box.corners()
    return list(zip(corners, corners[1:] + corners[:1], strict=True))


def advance(pose, linear, angular, duration):
    heading = pose.yaw + angular * duration / 2.0
    return Pose2D(
        pose.x + linear * duration * math.cos(heading),
        pose.y + linear * duration * math.sin(heading),
        wrap_angle(pose.yaw + angular * duration),
    )


def ray_distance(origin, direction, edges):
    dx, dy = math.cos(direction), math.sin(direction)
    nearest = SENSOR_RANGE
    for (ax, ay), (bx, by) in edges:
        ex, ey = bx - ax, by - ay
        denominator = dx * ey - dy * ex
        if abs(denominator) < 1e-12:
            continue
        distance = ((ax - origin[0]) * ey - (ay - origin[1]) * ex) / denominator
        along = ((ax - origin[0]) * dy - (ay - origin[1]) * dx) / denominator
        if 0.0 <= distance < nearest and 0.0 <= along <= 1.0:
            nearest = distance
    return nearest if nearest < SENSOR_RANGE else math.inf


class KinematicWorld(Node):
    def __init__(self, scenario_directory):
        super().__init__('kinematic_world')
        metadata = load_metadata(scenario_directory)
        self._station_x = metadata['target']['x']
        self._station_half_width = metadata['target']['panel_width'] / 2.0
        self._edges = self._static_edges(metadata)
        self._steps = 0
        self._robots = {}
        self._sensor_publishers = {}
        self._clock_publisher = self.create_publisher(Clock, '/clock', 10)
        for robot_id, start in enumerate(metadata['starts'], start=1):
            self._add_robot(robot_id, start)
        reset = find_topic('/mission/reset')
        self.create_subscription(
            get_message(reset['type']),
            '/mission/reset',
            self._reset,
            build_qos(reset),
        )
        self.create_timer(TIME_STEP, self._step)

    def _static_edges(self, metadata):
        size = metadata['arena_size']
        station = Box(
            self._station_x + STATION_THICKNESS / 2.0,
            metadata['target']['y'],
            STATION_THICKNESS,
            metadata['target']['panel_width'],
        )
        boxes = [Box(0.0, 0.0, size, size), station]
        boxes += [Box(**obstacle) for obstacle in metadata['obstacles']]
        return [edge for box in boxes for edge in edges_of(box)]

    def _add_robot(self, robot_id, start):
        pose = Pose2D(start['x'], start['y'], start['yaw'])
        robot = SimulatedRobot(pose, start['battery'], pose)
        self._robots[robot_id] = robot
        names = ('wheel/odom', 'imu', 'scan', 'contact', 'battery')
        self._sensor_publishers[robot_id] = {
            name: self._publisher(robot_id, name) for name in names
        }
        entry = find_topic('cmd_vel')
        self.create_subscription(
            Twist,
            f'/robot_{robot_id}/cmd_vel',
            lambda message: self._remember_command(robot, message),
            build_qos(entry),
        )

    def _publisher(self, robot_id, name):
        entry = find_topic(name)
        topic = f'/robot_{robot_id}/{name}'
        return self.create_publisher(get_message(entry['type']), topic, build_qos(entry))

    @property
    def _time(self):
        return self._steps * TIME_STEP

    def _remember_command(self, robot, message):
        robot.command, robot.command_time = message, self._time

    def _reset(self, _):
        for robot in self._robots.values():
            robot.pose = robot.start

    def _step(self):
        self._steps += 1
        for robot in self._robots.values():
            self._move(robot)
        stamp = Time(nanoseconds=round(self._time * 1e9)).to_msg()
        self._clock_publisher.publish(Clock(clock=stamp))
        if self._steps % STEPS_PER_SAMPLE == 0:
            for robot_id in self._robots:
                self._publish_sensors(robot_id, stamp)
        if self._steps % STEPS_PER_BATTERY_REPORT == 0:
            for robot_id, robot in self._robots.items():
                message = BatteryState(percentage=robot.battery)
                self._sensor_publishers[robot_id]['battery'].publish(message)

    def _move(self, robot):
        if self._time - robot.command_time > COMMAND_TIMEOUT:
            robot.command = Twist()
        linear, angular = robot.command.linear.x, robot.command.angular.z
        moved = advance(robot.pose, linear, angular, TIME_STEP)
        beside_panel = abs(moved.y) <= self._station_half_width
        robot.touching = beside_panel and moved.x + HALF_BODY_LENGTH >= self._station_x
        if robot.touching and linear > 0.0:
            linear = 0.0
            moved = advance(robot.pose, linear, angular, TIME_STEP)
        robot.pose = moved
        robot.wheel = advance(robot.wheel, linear, angular, TIME_STEP)

    def _publish_sensors(self, robot_id, stamp):
        robot, publishers = self._robots[robot_id], self._sensor_publishers[robot_id]
        imu = Imu()
        imu.header.stamp = stamp
        imu.angular_velocity.z = robot.command.angular.z
        publishers['imu'].publish(imu)
        odometry = Odometry()
        odometry.header.stamp = stamp
        odometry.pose.pose = message_from_pose(robot.wheel)
        publishers['wheel/odom'].publish(odometry)
        publishers['scan'].publish(self._scan(robot_id, robot, stamp))
        publishers['contact'].publish(Bool(data=robot.touching))

    def _scan(self, robot_id, robot, stamp):
        pose = robot.pose
        origin = (
            pose.x + SENSOR_OFFSET * math.cos(pose.yaw),
            pose.y + SENSOR_OFFSET * math.sin(pose.yaw),
        )
        edges = list(self._edges)
        for other_id, other in self._robots.items():
            if other_id != robot_id:
                edges += edges_of(Box(other.pose.x, other.pose.y, 0.19, 0.12, other.pose.yaw))
        message = LaserScan(
            angle_min=BEAM_ANGLES[0],
            angle_max=BEAM_ANGLES[-1],
            angle_increment=BEAM_ANGLES[1] - BEAM_ANGLES[0],
            range_max=SENSOR_RANGE,
        )
        message.header.stamp = stamp
        message.ranges = [ray_distance(origin, pose.yaw + a, edges) for a in BEAM_ANGLES]
        return message


def main():
    rclpy.init()
    node = KinematicWorld(sys.argv[1])
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
