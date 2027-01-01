import math
from functools import lru_cache
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose, PoseStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message
from swarm_interfaces.msg import SwarmEvent

from swarm_common.angles import yaw_from_quaternion
from swarm_common.types import Pose2D

ROBOT_PREFIX = '/robot_'


@lru_cache(maxsize=1)
def load_contract():
    share = Path(get_package_share_directory('swarm_interfaces'))
    text = (share / 'config' / 'topic_contract.yaml').read_text(encoding='utf-8')
    return yaml.safe_load(text)


def find_topic(name):
    contract = load_contract()
    if name in contract['shared_topics']:
        return contract['shared_topics'][name]
    return {**contract['robot_topics'], **contract['internal_topics']}[name]


def build_qos(entry):
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=entry['depth'],
        reliability=ReliabilityPolicy[entry['reliability'].upper()],
        durability=DurabilityPolicy[entry['durability'].upper()],
    )


def pose_from_message(pose):
    return Pose2D(pose.position.x, pose.position.y, yaw_from_quaternion(pose.orientation))


def message_from_pose(pose):
    message = Pose()
    message.position.x, message.position.y = pose.x, pose.y
    message.orientation.z = math.sin(pose.yaw / 2.0)
    message.orientation.w = math.cos(pose.yaw / 2.0)
    return message


def stamped_pose(pose, stamp):
    message = PoseStamped(pose=message_from_pose(pose))
    message.header.stamp = stamp
    message.header.frame_id = 'map'
    return message


def seconds_from(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class SwarmNode(Node):
    def __init__(self, name):
        super().__init__(name)
        self.robot_id = self.read('robot_id', Parameter.Type.INTEGER)
        self.profile = self.read('profile', Parameter.Type.STRING)

    def read(self, name, kind=Parameter.Type.DOUBLE):
        if not self.has_parameter(name):
            self.declare_parameter(name, kind)
        return self.get_parameter(name).value

    def read_group(self, prefix, names):
        return {name: self.read(f'{prefix}.{name}') for name in names}

    def read_profiled(self, name):
        return self.read(f'{name}_{self.profile}')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def stamp(self):
        return self.get_clock().now().to_msg()

    def publish_to(self, name):
        entry = find_topic(name)
        return self.create_publisher(get_message(entry['type']), name, build_qos(entry))

    def listen_to(self, name, callback, robot_id=None):
        entry = find_topic(name)
        topic = name if robot_id is None else f'{ROBOT_PREFIX}{robot_id}/{name}'
        return self.create_subscription(
            get_message(entry['type']), topic, callback, build_qos(entry)
        )

    def event(self, kind, subject_id, epoch, **details):
        message = SwarmEvent(
            type=int(kind),
            reporter_id=self.robot_id,
            subject_id=subject_id,
            epoch=epoch,
            **details,
        )
        message.stamp = self.stamp()
        return message

    def every(self, rate_hz, callback):
        return self.create_timer(1.0 / rate_hz, callback)


class PeerPoses:
    def __init__(self, node):
        self._node = node
        self._poses = {}
        self._subscriptions = {}
        self._phases = {}
        self._last_seen = {}
        node.listen_to('/swarm/heartbeat', self._on_heartbeat)

    def _on_heartbeat(self, message):
        robot_id = message.robot_id
        if robot_id == self._node.robot_id:
            return
        self._phases[robot_id] = message.state.value
        self._last_seen[robot_id] = self._node.now()
        if robot_id not in self._subscriptions:
            self._poses[robot_id] = pose_from_message(message.pose)
            self._subscriptions[robot_id] = self._node.listen_to(
                'odom', lambda odometry: self._on_odometry(robot_id, odometry), robot_id
            )

    def _on_odometry(self, robot_id, message):
        self._poses[robot_id] = pose_from_message(message.pose.pose)

    def all(self):
        return dict(self._poses)

    def phases(self):
        return dict(self._phases)

    def moving(self, phases, timeout):
        now = self._node.now()
        return [
            pose
            for robot_id, pose in self._poses.items()
            if self._phases[robot_id] in phases and now - self._last_seen[robot_id] <= timeout
        ]
