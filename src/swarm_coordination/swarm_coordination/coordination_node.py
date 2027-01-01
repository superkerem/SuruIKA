import math
from dataclasses import dataclass

from rclpy.parameter import Parameter
from std_msgs.msg import Float32
from swarm_common.grid import ObstacleField
from swarm_common.node import (
    PeerPoses,
    SwarmNode,
    message_from_pose,
    pose_from_message,
    stamped_pose,
)
from swarm_common.runner import run_node
from swarm_common.types import Formation, MissionPhase
from swarm_interfaces.msg import ElectionMessage, Heartbeat, LeaderAnnouncement

from swarm_coordination.coordinator import (
    CoordinationEvent,
    CoordinationSettings,
    LeadershipNotice,
    SwarmCoordinator,
)
from swarm_coordination.election import AcknowledgeElection, RequestElection
from swarm_coordination.formation import (
    FormationSettings,
    corridor_width,
    formation_lag,
    slot_parameters,
    slot_pose,
)
from swarm_coordination.guidance import FollowerGuidance, GuidanceSettings, LeaderTrail
from swarm_coordination.membership import Member


@dataclass(frozen=True)
class RangeReading:
    angle: float
    distance: float


class CoordinationNode(SwarmNode):
    def __init__(self):
        super().__init__('coordination_node')
        self._formation = self._read_formation()
        self._coordinator = SwarmCoordinator(
            self.robot_id, self._read_coordination(), self._formation
        )
        resolution = self.read('grid_resolution')
        obstacles = ObstacleField(resolution, self.read('formation.path_clearance'))
        guidance = GuidanceSettings(
            trail_spacing=self.read('formation.trail_spacing'),
            trail_lookahead=self.read('formation.trail_lookahead'),
            trail_view_distance=self.read('formation.trail_view_distance'),
            yield_distance=self.read('formation.yield_distance'),
            yield_angle=math.radians(self.read('formation.yield_angle_deg')),
            passing_offset=self.read('formation.passing_offset'),
        )
        self._obstacles = obstacles
        self._guidance = FollowerGuidance(guidance, obstacles)
        self._trail_spacing = guidance.trail_spacing
        self._trails = {}
        self._pose = None
        self._battery = None
        self._has_target = False
        self._phase = MissionPhase.IDLE
        self._corridor = math.inf
        self._peers = PeerPoses(self)

        self._heartbeat_publisher = self.publish_to('/swarm/heartbeat')
        self._leader_publisher = self.publish_to('/swarm/leader')
        self._election_publisher = self.publish_to('/swarm/election')
        self._event_publisher = self.publish_to('/swarm/events')
        self._formation_publisher = self.publish_to('formation_target')
        self._lag_publisher = self.publish_to('formation_lag')
        self.listen_to('odom', self._on_odometry)
        self.listen_to('battery', self._on_battery)
        self.listen_to('scan', self._on_scan)
        self.listen_to('mission_state', self._on_mission_state)
        self.listen_to('/mission/target', self._on_target)
        self.listen_to('/swarm/heartbeat', self._on_heartbeat)
        self.listen_to('/swarm/leader', self._on_leader)
        self.listen_to('/swarm/election', self._on_election)
        self.listen_to('/swarm/map_updates', self._on_map_update)
        self.listen_to('/mission/reset', self._on_reset)
        self.create_timer(self.read('T_h'), self._send_heartbeat)
        self.every(self.read('control_rate_hz'), self._tick)

    def _read_formation(self):
        names = ['distance', 'angle_deg', 'column_corridor_width', 'column_release_width']
        names += ['column_hold_time', 'corridor_margin']
        adaptive = self.read('formation.adaptive_corridor_width', Parameter.Type.BOOL)
        return FormationSettings(
            **self.read_group('formation', names), adaptive_corridor_width=adaptive
        )

    def _read_coordination(self):
        return CoordinationSettings(
            heartbeat_timeout=self.read('T_d'),
            reply_timeout=self.read('T_ok'),
            claim_timeout=self.read('election_claim_timeout'),
            battery_weight=self.read('battery_weight'),
            distance_weight=self.read('distance_weight'),
            max_distance=self.read_profiled('arena_size') * math.sqrt(2.0),
        )

    def _on_reset(self, _):
        self._coordinator.reset()
        self._obstacles.clear()
        self._trails.clear()
        self._has_target = False
        self._phase = MissionPhase.IDLE

    def _on_odometry(self, message):
        self._pose = pose_from_message(message.pose.pose)

    def _on_battery(self, message):
        self._battery = message.percentage

    def _on_scan(self, message):
        self._corridor = corridor_width(
            [
                RangeReading(message.angle_min + index * message.angle_increment, distance)
                for index, distance in enumerate(message.ranges)
            ]
        )

    def _on_mission_state(self, message):
        self._phase = MissionPhase(message.value)

    def _on_target(self, message):
        self._coordinator.set_target((message.position.x, message.position.y))
        self._has_target = True

    def _on_map_update(self, message):
        if message.source == message.SOURCE_SENSOR:
            self._obstacles.add([(cell.x, cell.y) for cell in message.cells])

    def _on_heartbeat(self, message):
        if message.robot_id == self.robot_id:
            return
        member = Member(
            message.robot_id,
            pose_from_message(message.pose),
            message.battery,
            MissionPhase(message.state.value),
            message.priority_score,
            message.epoch,
        )
        self._perform(self._coordinator.on_heartbeat(member, self.now()))

    def _on_leader(self, message):
        notice = LeadershipNotice(
            message.epoch,
            message.priority_score,
            Formation(message.formation),
            tuple(message.formation_order),
        )
        self._perform(self._coordinator.on_notice(message.leader_id, notice, self.now()))

    def _on_election(self, message):
        if message.receiver_id != self.robot_id or not self._is_ready():
            return
        if message.type == ElectionMessage.OK:
            self._coordinator.on_acknowledge(message.sender_id, self.now())
            return
        known = self._coordinator.members.get(message.sender_id)
        sender = Member(
            message.sender_id,
            known.pose if known else self._pose,
            known.battery if known else self._battery,
            MissionPhase.LEADER_ELECTION,
            message.priority_score,
        )
        self._perform(
            self._coordinator.on_request(self._own_member(), sender, message.epoch, self.now())
        )

    def _own_member(self):
        score = self._coordinator.score(self._battery, self._pose)
        epoch = self._coordinator.election.epoch
        return Member(self.robot_id, self._pose, self._battery, self._phase, score, epoch)

    def _is_ready(self):
        return self._pose is not None and self._battery is not None

    def _tick(self):
        if not self._is_ready():
            return
        self._record_trails()
        active = self._has_target and self._phase is not MissionPhase.IDLE
        actions = self._coordinator.tick(self._own_member(), active, self._corridor, self.now())
        self._perform(actions)
        self._publish_formation_target()
        self._publish_formation_lag()

    def _record_trails(self):
        for robot_id, pose in self._peers.all().items():
            trail = self._trails.setdefault(robot_id, LeaderTrail(self._trail_spacing))
            trail.record(pose.point)

    def _publish_formation_target(self):
        index = self._coordinator.own_slot()
        leader_id = self._coordinator.election.leader_id
        leader = self._peers.all().get(leader_id)
        if index is None or leader is None:
            return
        length, bearing = slot_parameters(index, self._coordinator.view.formation, self._formation)
        slot = slot_pose(leader, length, bearing)
        target = self._guidance.target(
            self._pose, leader, slot, self._trails[leader_id], length
        )
        self._formation_publisher.publish(stamped_pose(target, self.stamp()))

    def _publish_formation_lag(self):
        if not self._coordinator.is_leader:
            return
        view, peers = self._coordinator.view, self._peers.all()
        followers = [peers.get(robot_id) for robot_id in view.order]
        lag = formation_lag(self._pose, followers, view.formation, self._formation)
        self._lag_publisher.publish(Float32(data=lag))

    def _send_heartbeat(self):
        if not self._is_ready():
            return
        own = self._own_member()
        message = Heartbeat(
            robot_id=self.robot_id,
            epoch=own.epoch,
            leader_id=self._coordinator.election.leader_id,
            pose=message_from_pose(own.pose),
            battery=float(self._battery),
            priority_score=own.score,
        )
        message.stamp = self.stamp()
        message.state.value = int(self._phase)
        self._heartbeat_publisher.publish(message)

    def _perform(self, actions):
        for action in actions:
            if isinstance(action, RequestElection):
                self._send_election(ElectionMessage.ELECTION, action.receiver_id)
            elif isinstance(action, AcknowledgeElection):
                self._send_election(ElectionMessage.OK, action.receiver_id)
            elif isinstance(action, LeadershipNotice):
                self._announce(action)
            elif isinstance(action, CoordinationEvent):
                self._report(action)

    def _send_election(self, kind, receiver_id):
        own = self._own_member()
        message = ElectionMessage(
            type=kind,
            sender_id=self.robot_id,
            receiver_id=receiver_id,
            epoch=own.epoch,
            priority_score=own.score,
        )
        message.stamp = self.stamp()
        self._election_publisher.publish(message)

    def _announce(self, notice):
        message = LeaderAnnouncement(
            leader_id=self.robot_id,
            epoch=notice.epoch,
            priority_score=notice.score,
            formation=int(notice.formation),
            formation_order=list(notice.order),
        )
        message.stamp = self.stamp()
        self._leader_publisher.publish(message)

    def _report(self, event):
        message = self.event(
            event.kind,
            event.subject_id,
            event.epoch,
            duration_ms=event.duration * 1000.0,
            detail=event.detail,
        )
        self._event_publisher.publish(message)
        self.get_logger().info(
            f'{event.kind.name} robot={event.subject_id} epoch={event.epoch} '
            f'duration={event.duration:.2f}s {event.detail}'
        )


def main():
    run_node(CoordinationNode)
