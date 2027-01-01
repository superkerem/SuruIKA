import math
from dataclasses import fields

from geometry_msgs.msg import Twist
from std_msgs.msg import Float32
from swarm_common.grid import GridIndexer, ObstacleField
from swarm_common.node import PeerPoses, SwarmNode, pose_from_message, seconds_from
from swarm_common.runner import run_node
from swarm_common.types import EventKind, LeadershipTracker, MissionPhase
from swarm_interfaces.msg import GridCell, MapUpdate

from swarm_control.controller import (
    NAVIGATION_PHASES,
    ControlInput,
    MotionController,
    RangeReading,
    SpeedSettings,
)
from swarm_control.motion import STOPPED
from swarm_control.potential_field import PotentialFieldSettings
from swarm_control.progress import ProgressMonitor, cells_ahead
from swarm_control.tracking import TrackingGains


class ControlNode(SwarmNode):
    def __init__(self):
        super().__init__('control_node')
        self._stuck_timeout = self.read('local_min_stuck_timeout')
        self._controller = MotionController(
            self._read_gains(),
            self._read_speeds(),
            self._read_field(),
            self.read('motion.sensor_offset'),
        )
        self._indexer = GridIndexer(self.read('grid_resolution'))
        self._obstacles = ObstacleField(self._indexer.resolution, 0.0)
        self._awareness = self.read('apf_d0_obstacle') + self.read('motion.body_radius')
        self._progress_radius = self.read('local_minimum.progress_radius')
        self._mark_distance = self.read('local_minimum.mark_distance')
        self._mark_half_width = self.read('local_minimum.mark_half_width')
        self._state_timeout = self.read('motion.state_timeout')
        self._log_odds = self._read_occupied_log_odds()
        self._leadership = LeadershipTracker()
        self._phase_time = self._pose_time = -math.inf
        self._pose = None
        self._readings = ()
        self._stop_requested = False
        self._reset()
        self._peers = PeerPoses(self)

        self._command_publisher = self.publish_to('cmd_vel')
        self._stall_publisher = self.publish_to('stall_time')
        self._map_publisher = self.publish_to('/swarm/map_updates')
        self._event_publisher = self.publish_to('/swarm/events')
        self.listen_to('odom', self._on_odometry)
        self.listen_to('scan', self._on_scan)
        self.listen_to('mission_state', self._on_mission_state)
        self.listen_to('formation_target', self._on_formation_target)
        self.listen_to('formation_lag', self._on_formation_lag)
        self.listen_to('approach_target', self._on_approach_target)
        self.listen_to('/swarm/path', self._on_path)
        self.listen_to('/swarm/leader', self._on_leader)
        self.listen_to('/mission/stop', self._on_stop)
        self.listen_to('/mission/reset', self._reset)
        self.listen_to('/swarm/map_updates', self._on_map_update)
        self.every(self.read('control_rate_hz'), self._tick)

    def _reset(self, _=None):
        self._progress = ProgressMonitor(self._progress_radius)
        self._leadership.clear()
        self._obstacles.clear()
        self._phase = MissionPhase.IDLE
        self._path = ()
        self._formation_target = None
        self._formation_lag = 0.0
        self._formation_order = []
        self._approach_target = None
        self._stall_time = 0.0
        self._stuck_reported = False

    def _read_gains(self):
        names = ['heading_gain', 'follow_linear_gain', 'follow_angular_gain', 'position_tolerance']
        return TrackingGains(
            lookahead_distance=self.read('lookahead_distance'),
            turn_in_place_angle=math.radians(self.read('tracking.turn_in_place_angle_deg')),
            **self.read_group('tracking', names),
        )

    def _read_speeds(self):
        external = {
            'max_speed',
            'approach_contact_speed',
            'brake_distance',
            'peer_brake_angle',
            'station_mask_distance',
            'peer_mask_radius',
            'follower_idle_distance',
            'leader_recovery_stall_time',
        }
        names = [f.name for f in fields(SpeedSettings) if f.name not in external]
        return SpeedSettings(
            max_speed=self.read_profiled('max_speed'),
            approach_contact_speed=self.read('final_approach_speed'),
            brake_distance=self.read('emergency_brake_distance'),
            leader_recovery_stall_time=self._stuck_timeout,
            peer_brake_angle=math.radians(self.read('motion.peer_brake_angle_deg')),
            station_mask_distance=self.read('station.mask_distance'),
            peer_mask_radius=self.read('map.peer_mask_radius'),
            follower_idle_distance=self.read('formation.idle_distance'),
            **self.read_group('motion', names),
        )

    def _read_field(self):
        names = ['obstacle_gain', 'robot_gain', 'linear_coupling', 'angular_coupling']
        return PotentialFieldSettings(
            obstacle_range=self.read('apf_d0_obstacle'),
            robot_range=self.read('apf_d0_robot'),
            minimum_distance=self.read('apf.minimum_distance'),
            passing_bias=self.read('apf.passing_bias'),
            priority_scale=self.read('apf.priority_scale'),
            **self.read_group('apf', names),
        )

    def _read_occupied_log_odds(self):
        probability = self.read('map.occupied_probability')
        return math.log(probability / (1.0 - probability))

    def _on_odometry(self, message):
        self._pose = pose_from_message(message.pose.pose)
        self._pose_time = self.now()

    def _on_scan(self, message):
        self._readings = tuple(
            RangeReading(message.angle_min + index * message.angle_increment, distance)
            for index, distance in enumerate(message.ranges)
        )

    def _on_mission_state(self, message):
        self._phase = MissionPhase(message.value)
        self._phase_time = self.now()

    def _on_formation_target(self, message):
        self._formation_target = pose_from_message(message.pose)

    def _on_formation_lag(self, message):
        self._formation_lag = message.data

    def _on_approach_target(self, message):
        self._approach_target = pose_from_message(message.pose)

    def _on_path(self, message):
        if seconds_from(message.header.stamp) >= self._leadership.since:
            self._path = tuple((p.pose.position.x, p.pose.position.y) for p in message.poses)

    def _on_leader(self, message):
        accepted = self._leadership.announce(
            message.leader_id, message.epoch, message.priority_score, seconds_from(message.stamp)
        )
        self._formation_order = list(message.formation_order)
        if accepted:
            self._path = ()
            self._formation_target = None

    def _on_stop(self, message):
        self._stop_requested = message.data
        if self._stop_requested:
            self._send(STOPPED)

    def _on_map_update(self, message):
        if message.source == MapUpdate.SOURCE_SENSOR:
            self._obstacles.add([(cell.x, cell.y) for cell in message.cells])

    def _tick(self):
        if not self._has_fresh_state():
            self._send(STOPPED)
            return
        seen = self._observe()
        self._send(self._controller.command(seen))
        self._watch_progress(seen)

    def _has_fresh_state(self):
        oldest = min(self._phase_time, self._pose_time)
        return self._pose is not None and self.now() - oldest <= self._state_timeout

    def _yielding_ids(self):
        if self._leadership.leader_id == self.robot_id:
            return self._formation_order
        if self.robot_id not in self._formation_order:
            return []
        return self._formation_order[self._formation_order.index(self.robot_id) + 1:]

    def _observe(self):
        peers = self._peers.all()
        return ControlInput(
            pose=self._pose,
            phase=self._phase,
            is_leader=self._leadership.leader_id == self.robot_id,
            path=self._path,
            formation_lag=self._formation_lag,
            stall_time=self._stall_time,
            formation_target=self._formation_target,
            approach_target=self._approach_target,
            readings=self._readings,
            peers=tuple(peers.values()),
            yielding_peers=tuple(peers[i] for i in self._yielding_ids() if i in peers),
            mapped_points=tuple(
                self._obstacles.nearest_occupied(self._pose.point, self._awareness)
            ),
            stop_requested=self._stop_requested,
        )

    def _watch_progress(self, seen):
        wants_to_move = self._controller.wants_to_move(seen)
        self._stall_time = self._progress.update(seen.pose.point, wants_to_move, self.now())
        self._stall_publisher.publish(Float32(data=self._stall_time))
        stuck = self._stall_time >= self._stuck_timeout and seen.phase in NAVIGATION_PHASES
        if stuck and not self._stuck_reported:
            self._report_local_minimum(seen)
        self._stuck_reported = stuck

    def _report_local_minimum(self, seen):
        if seen.is_leader:
            cells = cells_ahead(
                self._indexer, seen.pose, self._mark_distance, self._mark_half_width
            )
            message = MapUpdate(
                robot_id=self.robot_id,
                source=MapUpdate.SOURCE_LOCAL_MINIMUM,
                resolution=self._indexer.resolution,
                cells=[GridCell(x=x, y=y, log_odds=self._log_odds) for x, y in cells],
            )
            message.header.stamp = self.stamp()
            message.header.frame_id = 'map'
            self._map_publisher.publish(message)
        self._event_publisher.publish(
            self.event(EventKind.LOCAL_MINIMUM, self.robot_id, self._leadership.epoch)
        )
        self.get_logger().info(f'LOCAL_MINIMUM robot={self.robot_id}')

    def _send(self, velocity):
        message = Twist()
        message.linear.x = velocity.linear
        message.angular.z = velocity.angular
        self._command_publisher.publish(message)


def main():
    run_node(ControlNode)
