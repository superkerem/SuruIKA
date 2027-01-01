import math

from swarm_common.grid import ObstacleField
from swarm_common.node import SwarmNode, pose_from_message, seconds_from, stamped_pose
from swarm_common.runner import run_node
from swarm_common.types import EventKind, LeadershipTracker, MissionPhase
from swarm_interfaces.msg import MissionState

from swarm_mission.state_machine import (
    ACTIVE_PHASES,
    FINISHED_PHASES,
    MissionLimits,
    MissionStateMachine,
    Observation,
)
from swarm_mission.station import Station


class MissionNode(SwarmNode):
    def __init__(self):
        super().__init__('mission_node')
        self._limits = MissionLimits(
            ground_silence=self.read('gs_heartbeat_timeout'),
            battery_low=self.read('battery_low_threshold'),
            stall_time=self.read('disable_stuck_timeout'),
            approach_timeout=self.read('final_approach_timeout'),
        )
        self._obstacles = ObstacleField(
            self.read('grid_resolution'), self.read('station.sight_clearance')
        )
        self._standoff = self.read('station.standoff_distance')
        self._contact_distance = self.read('station.contact_distance')
        self._station_shape = {
            'normal': math.radians(self.read('station.normal_deg')),
            'width': self.read(f'station.width_{self.profile}'),
            'slot_spacing': self.read('station.slot_spacing'),
            'occupied_ratio': self.read('station.occupied_ratio'),
        }
        self._leadership = LeadershipTracker()
        self._pose = None
        self._battery = 1.0
        self._contact = False
        self._stop_requested = False
        self._ground_time = None
        self._followed_peers = set()
        self._reset()

        self._state_publisher = self.publish_to('mission_state')
        self._approach_publisher = self.publish_to('approach_target')
        self._event_publisher = self.publish_to('/swarm/events')
        self.listen_to('odom', self._on_odometry)
        self.listen_to('battery', self._on_battery)
        self.listen_to('contact', self._on_contact)
        self.listen_to('stall_time', self._on_stall_time)
        self.listen_to('planning_active', self._on_planning_active)
        self.listen_to('/mission/target', self._on_target)
        self.listen_to('/mission/stop', self._on_stop)
        self.listen_to('/mission/reset', self._reset)
        self.listen_to('/ground_station/heartbeat', self._on_ground_heartbeat)
        self.listen_to('/swarm/leader', self._on_leader)
        self.listen_to('/swarm/events', self._on_event)
        self.listen_to('/swarm/heartbeat', self._on_heartbeat)
        self.listen_to('/swarm/map_updates', self._on_map_update)
        self.every(self.read('mission_rate_hz'), self._tick)

    def _reset(self, _=None):
        self._machine = MissionStateMachine(self._limits)
        self._leadership.clear()
        self._obstacles.clear()
        self._station = None
        self._slot = None
        self._mission = None
        self._stall_time = 0.0
        self._planning_active = False
        self._peers = {}
        self._contacts = {}

    def _on_odometry(self, message):
        self._pose = pose_from_message(message.pose.pose)

    def _on_battery(self, message):
        self._battery = message.percentage

    def _on_contact(self, message):
        self._contact = message.data

    def _on_stall_time(self, message):
        self._stall_time = message.data

    def _on_planning_active(self, message):
        self._planning_active = message.data

    def _on_stop(self, message):
        self._stop_requested = message.data
        self._tick()

    def _on_ground_heartbeat(self, _):
        self._ground_time = self.now()

    def _on_target(self, message):
        self._mission = message
        self._station = Station(message.position.x, message.position.y, **self._station_shape)
        self._ground_time = self.now()

    def _on_leader(self, message):
        self._leadership.announce(
            message.leader_id, message.epoch, message.priority_score, seconds_from(message.stamp)
        )

    def _on_event(self, message):
        lost = message.type == EventKind.LEADER_LOST and message.reporter_id == self.robot_id
        if lost and message.subject_id == self._leadership.leader_id:
            self._leadership.clear()

    def _on_heartbeat(self, message):
        phase = MissionPhase(message.state.value)
        if message.robot_id != self.robot_id:
            if message.robot_id not in self._followed_peers:
                self._followed_peers.add(message.robot_id)
                self._follow_approach_of(message.robot_id)
            self._peers[message.robot_id] = (pose_from_message(message.pose).point, phase)
        if message.robot_id == self._leadership.leader_id and phase in FINISHED_PHASES:
            self._leadership.clear()

    def _follow_approach_of(self, robot_id):
        self.listen_to(
            'approach_target',
            lambda message: self._remember_contact(robot_id, message),
            robot_id,
        )

    def _remember_contact(self, robot_id, message):
        self._contacts[robot_id] = pose_from_message(message.pose).point

    def _on_map_update(self, message):
        if message.source == message.SOURCE_SENSOR:
            self._obstacles.add([(cell.x, cell.y) for cell in message.cells])

    def _tick(self):
        if self._pose is None:
            return
        if self._station and self._needs_slot():
            self._slot = self._assign_slot()
        for kind in self._machine.step(self._observe()):
            self._event_publisher.publish(
                self.event(kind, self.robot_id, self._leadership.epoch)
            )
            self.get_logger().info(f'{kind.name} robot={self.robot_id}')
        self._state_publisher.publish(MissionState(value=int(self._machine.phase)))
        if self._machine.phase is MissionPhase.FINAL_APPROACH:
            contact = self._station.contact_pose(self._slot)
            self._approach_publisher.publish(stamped_pose(contact, self.stamp()))

    def _needs_slot(self):
        if self._machine.phase is not MissionPhase.FINAL_APPROACH:
            return True
        stronger = {i: p for i, p in self._claims().items() if i < self.robot_id}
        return self._station.is_taken(self._slot, [*self._finished_points(), *stronger.values()])

    def _finished_points(self):
        return [point for point, phase in self._peers.values() if phase in FINISHED_PHASES]

    def _claims(self):
        return {
            robot_id: self._contacts[robot_id]
            for robot_id, (_, phase) in self._peers.items()
            if phase is MissionPhase.FINAL_APPROACH and robot_id in self._contacts
        }

    def _assign_slot(self):
        claims = self._claims()
        participants = {
            robot_id: point
            for robot_id, (point, phase) in self._peers.items()
            if phase in ACTIVE_PHASES and robot_id not in claims
        }
        participants[self.robot_id] = self._pose.point
        taken = [*self._finished_points(), *claims.values()]
        return self._station.assign_slot(self.robot_id, participants, taken)

    def _observe(self):
        now = self.now()
        if self._station is None:
            return Observation(now=now, stop_requested=self._stop_requested)
        point = self._pose.point
        standoff = self._station.standoff_point(self._slot, self._standoff)
        depth = math.cos(self._station.normal) * (point[0] - self._station.x) + math.sin(
            self._station.normal
        ) * (point[1] - self._station.y)
        return Observation(
            now=now,
            mission_id=self._mission.mission_id,
            leader_known=self._leadership.leader_id != 0,
            planning_active=self._planning_active,
            distance_to_target=math.dist(point, (self._station.x, self._station.y)),
            approach_distance=self._mission.approach_distance,
            line_of_sight=self._obstacles.is_segment_free(point, standoff),
            arrival_contact=self._contact and depth <= self._contact_distance,
            stop_requested=self._stop_requested,
            ground_silence=now - self._ground_time,
            battery=self._battery,
            stall_time=self._stall_time,
        )


def main():
    run_node(MissionNode)
