import time

from geometry_msgs.msg import PointStamped
from rclpy.parameter import Parameter
from std_msgs.msg import Bool, Empty, Header
from std_srvs.srv import SetBool, Trigger
from swarm_common.node import SwarmNode
from swarm_common.runner import run_node
from swarm_common.types import MissionPhase
from swarm_interfaces.msg import MissionState, MissionStatus, MissionTarget
from swarm_interfaces.srv import StartMission

from swarm_ground_station.mission_desk import (
    DeskCommand,
    DeskSettings,
    DeskState,
    MissionDesk,
    RobotReport,
)


class GroundStationNode(SwarmNode):
    def __init__(self):
        super().__init__('ground_station_node')
        self._station = self.read('station_x'), self.read('station_y')
        self._approach_distance = self.read_profiled('approach_distance')
        self._desk = MissionDesk(
            DeskSettings(
                heartbeat_timeout=self.read('T_d'),
                settle_time=self.read('ground_station.reset_settle_time'),
                station_tolerance=self.read('ground_station.station_tolerance'),
                arena_size=self.read_profiled('arena_size'),
                team_size=self.read('team_size', Parameter.Type.INTEGER),
                station=self._station,
            )
        )
        self._autostart = self.read('autostart', Parameter.Type.BOOL)
        self._algorithm = self.read('algorithm', Parameter.Type.STRING)
        self._mission_id = int(time.time())
        self._heartbeats = {}

        self._target_publisher = self.publish_to('/mission/target')
        self._stop_publisher = self.publish_to('/mission/stop')
        self._reset_publisher = self.publish_to('/mission/reset')
        self._status_publisher = self.publish_to('/mission/status')
        self._heartbeat_publisher = self.publish_to('/ground_station/heartbeat')
        self._station_publisher = self.publish_to('/ground_station/station')
        self.listen_to('/swarm/heartbeat', self._on_heartbeat)
        self.create_service(StartMission, '/ground_station/start', self._on_start)
        self.create_service(SetBool, '/ground_station/stop', self._on_stop)
        self.create_service(Trigger, '/ground_station/reset', self._on_reset)
        self.create_timer(self.read('T_h'), self._send_heartbeat)
        self.every(self.read('ground_station.status_rate_hz'), self._send_status)
        self.every(self.read('mission_rate_hz'), self._tick)
        self._publish_station()

    def _publish_station(self):
        message = PointStamped()
        message.header.frame_id = 'map'
        message.point.x, message.point.y = self._station
        self._station_publisher.publish(message)

    def _on_heartbeat(self, message):
        self._heartbeats[message.robot_id] = message
        phase = MissionPhase(message.state.value)
        report = RobotReport(message.robot_id, phase, message.leader_id, message.epoch)
        self._desk.on_report(report, self.now())

    def _on_start(self, request, response):
        reply = self._start((request.position.x, request.position.y), request.algorithm)
        response.accepted, response.message = reply.accepted, reply.message
        return response

    def _on_stop(self, request, response):
        reply, commands = self._desk.request_stop(request.data)
        self._execute(commands)
        response.success, response.message = reply.accepted, reply.message
        self.get_logger().info(reply.message)
        return response

    def _on_reset(self, _, response):
        reply, commands = self._desk.request_reset(self.now())
        self._execute(commands)
        response.success, response.message = reply.accepted, reply.message
        self.get_logger().info(reply.message)
        return response

    def _start(self, target, algorithm):
        reply = self._desk.request_start(target, algorithm, self.now())
        self.get_logger().info(reply.message)
        if reply.accepted:
            self._mission_id += 1
            message = MissionTarget(
                mission_id=self._mission_id,
                approach_distance=self._approach_distance,
                algorithm=algorithm,
            )
            message.header.stamp = self.stamp()
            message.header.frame_id = 'map'
            message.position.x, message.position.y = target
            self._target_publisher.publish(message)
        return reply

    def _tick(self):
        self._execute(self._desk.tick(self.now()))
        waiting = self._autostart and self._desk.state is DeskState.READY
        if waiting and self._desk.is_team_ready(self.now()):
            self._autostart = False
            self._start(self._station, self._algorithm)

    def _execute(self, commands):
        for command in commands:
            if command is DeskCommand.RESET_ROBOTS:
                self._heartbeats.clear()
                self._reset_publisher.publish(Empty())
            else:
                self._stop_publisher.publish(Bool(data=command is DeskCommand.ENGAGE_STOP))

    def _send_heartbeat(self):
        self._heartbeat_publisher.publish(
            Header(stamp=self.stamp(), frame_id='ground_station')
        )

    def _send_status(self):
        summary = self._desk.summary(self.now())
        message = MissionStatus(
            mission_id=self._mission_id if self._desk.state is DeskState.RUNNING else 0,
            phase=MissionState(value=int(summary.phase)),
            leader_id=summary.leader_id,
            epoch=summary.epoch,
            total_robots=summary.total,
            completed_robots=summary.completed,
            remaining_robots=summary.remaining,
            inactive_robots=summary.inactive,
            robots=[self._heartbeats[i] for i in sorted(self._heartbeats)],
        )
        message.stamp = self.stamp()
        self._status_publisher.publish(message)


def main():
    run_node(GroundStationNode)
