import time
from pathlib import Path

import pytest
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rosidl_runtime_py.utilities import get_message
from swarm_common.node import build_qos, find_topic
from swarm_common.types import EventKind, MissionPhase, ReplanTrigger
from swarm_control.control_node import ControlNode
from swarm_interfaces.msg import LeaderAnnouncement, MapUpdate, MissionState, MissionTarget
from swarm_planning.planning_node import PlanningNode

CONFIG_DIR = Path(__file__).parents[1] / 'config'
ROBOT_ID = 2
STUCK_TIMEOUT = 5.0
INACTIVITY_TIMEOUT = 10.0
WARM_UP = 5.0


class StuckLeader(Node):
    def __init__(self):
        super().__init__('stuck_leader')
        self.received = {}
        self.odometry = self.publisher('odom')
        self.state = self.publisher('mission_state')
        self.target = self.publisher('/mission/target')
        self.leader = self.publisher('/swarm/leader')
        for name in ('/swarm/map_updates', '/swarm/events', '/swarm/path'):
            self.listen(name)

    def publisher(self, name):
        entry = find_topic(name)
        return self.create_publisher(get_message(entry['type']), name, build_qos(entry))

    def listen(self, name):
        entry = find_topic(name)
        messages = self.received.setdefault(name, [])
        self.create_subscription(
            get_message(entry['type']),
            name,
            lambda message: messages.append((time.monotonic(), message)),
            build_qos(entry),
        )

    def start_mission(self):
        mission = MissionTarget(mission_id=1, approach_distance=1.0, algorithm='dstar_lite')
        mission.position.x = 2.65
        self.target.publish(mission)
        claim = LeaderAnnouncement(leader_id=ROBOT_ID, epoch=1)
        claim.stamp = self.get_clock().now().to_msg()
        self.leader.publish(claim)
        self.create_timer(0.05, self.stand_still)

    def stand_still(self):
        odometry = Odometry()
        odometry.pose.pose.position.x = -2.0
        odometry.pose.pose.orientation.w = 1.0
        self.odometry.publish(odometry)
        self.state.publish(MissionState(value=int(MissionPhase.NAVIGATING)))

    def events(self, kind):
        return [(t, m) for t, m in self.received['/swarm/events'] if m.type == kind]


@pytest.fixture
def system():
    arguments = ['--ros-args', '-r', f'__ns:=/robot_{ROBOT_ID}', '-p', f'robot_id:={ROBOT_ID}']
    for name in ('swarm_params.yaml', 'profile_field.yaml'):
        arguments += ['--params-file', str(CONFIG_DIR / name)]
    rclpy.init(args=arguments)
    nodes = [ControlNode(), PlanningNode(), StuckLeader()]
    executor = SingleThreadedExecutor()
    for node in nodes:
        executor.add_node(node)
    yield nodes[-1], executor
    executor.shutdown()
    for node in nodes:
        node.destroy_node()
    rclpy.shutdown()


def spin_until(executor, condition, timeout):
    deadline = time.monotonic() + timeout
    while not condition() and time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.05)
    return condition()


def test_stuck_leader_marks_cells_and_replans(system):
    robot, executor = system
    connected = robot.target.get_subscription_count
    assert spin_until(executor, lambda: connected() > 0, WARM_UP)
    robot.start_mission()
    assert spin_until(executor, lambda: robot.events(EventKind.PATH_PLANNED), WARM_UP)
    planned_at = robot.events(EventKind.PATH_PLANNED)[0][0]

    assert spin_until(
        executor, lambda: robot.events(EventKind.REPLANNED), INACTIVITY_TIMEOUT
    )
    replanned_at, replanned = robot.events(EventKind.REPLANNED)[0]
    assert STUCK_TIMEOUT - 1.0 < replanned_at - planned_at < STUCK_TIMEOUT + 1.0
    assert replanned.trigger == ReplanTrigger.LOCAL_MINIMUM
    assert robot.events(EventKind.LOCAL_MINIMUM)[0][1].reporter_id == ROBOT_ID

    updates = [message for _, message in robot.received['/swarm/map_updates']]
    marked = {(cell.x, cell.y) for cell in updates[0].cells}
    assert updates[0].source == MapUpdate.SOURCE_LOCAL_MINIMUM
    assert {x for x, _ in marked} == {-17}
    assert (-17, 0) in marked

    assert spin_until(executor, lambda: len(robot.received['/swarm/path']) >= 2, WARM_UP)
    first, second = (path for _, path in robot.received['/swarm/path'][:2])
    assert first.poses != second.poses
