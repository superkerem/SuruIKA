from dataclasses import fields

from nav_msgs.msg import Odometry
from swarm_common.node import (
    PeerPoses,
    SwarmNode,
    message_from_pose,
    pose_from_message,
    seconds_from,
)
from swarm_common.runner import run_node
from swarm_common.types import MissionPhase, Pose2D
from swarm_interfaces.msg import GridCell, MapUpdate

from swarm_perception.ekf import DifferentialDriveEkf, EkfNoise, measured_velocity
from swarm_perception.occupancy import LogOddsMap, MapSettings, RangeReading

PERIOD_TOLERANCE = 0.99
MOVING_PHASES = frozenset(MissionPhase) - {MissionPhase.COMPLETED, MissionPhase.INACTIVE}


class PerceptionNode(SwarmNode):
    def __init__(self):
        super().__init__('perception_node')
        self._initial_pose = Pose2D(
            self.read('initial_x'), self.read('initial_y'), self.read('initial_yaw')
        )
        self._noise = EkfNoise(**self.read_group('ekf', [f.name for f in fields(EkfNoise)]))
        self._map_settings = MapSettings(
            **self.read_group('map', [f.name for f in fields(MapSettings)])
        )
        self._arena_size = self.read_profiled('arena_size')
        self._resolution = self.read('grid_resolution')
        self._sensor_offset = self.read('motion.sensor_offset')
        self._peer_timeout = self.read('T_d')
        self._ekf_period = 1.0 / self.read('ekf_rate_hz')
        self._imu_rate_hz = self.read('imu_rate_hz')
        self._map_period = 1.0 / self.read('map_rate_hz')
        self._reset()
        self._peers = PeerPoses(self)

        self._odometry_publisher = self.publish_to('odom')
        self._map_publisher = self.publish_to('/swarm/map_updates')
        self.listen_to('imu', self._on_imu)
        self.listen_to('wheel/odom', self._on_wheel_odometry)
        self.listen_to('scan', self._on_scan)
        self.listen_to('/swarm/map_updates', self._on_map_update)
        self.listen_to('/mission/reset', self._reset)

    def _reset(self, _=None):
        self._ekf = DifferentialDriveEkf(self._initial_pose, self._noise)
        self._map = LogOddsMap(self._resolution, self._arena_size, self._map_settings)
        self._imu_samples = []
        self._wheel_pose = None
        self._filter_time = None
        self._map_time = None

    def _on_imu(self, message):
        self._imu_samples.append(
            (seconds_from(message.header.stamp), message.angular_velocity.z)
        )

    def _on_wheel_odometry(self, message):
        time = seconds_from(message.header.stamp)
        wheel_pose = pose_from_message(message.pose.pose)
        if self._filter_time is not None:
            elapsed = time - self._filter_time
            if elapsed < self._ekf_period * PERIOD_TOLERANCE:
                return
            self._ekf.predict(elapsed)
            self._ekf.update_encoder(*measured_velocity(self._wheel_pose, wheel_pose, elapsed))
            rates = [rate for stamp, rate in self._imu_samples if self._filter_time < stamp <= time]
            if rates and len(rates) == round(elapsed * self._imu_rate_hz):
                self._ekf.update_imu(sum(rates) / len(rates))
        self._filter_time = time
        self._wheel_pose = wheel_pose
        self._imu_samples = [sample for sample in self._imu_samples if sample[0] > time]
        self._publish_odometry(message.header.stamp)

    def _publish_odometry(self, stamp):
        message = Odometry()
        message.header.stamp = stamp
        message.header.frame_id = 'map'
        message.child_frame_id = f'robot_{self.robot_id}/base_link'
        pose = self._ekf.pose
        message.pose.pose = message_from_pose(pose)
        covariance = message.pose.covariance
        for row, target in enumerate((0, 1, 5)):
            for column, source in enumerate((0, 1, 5)):
                covariance[6 * target + source] = float(self._ekf.covariance[row, column])
        message.twist.twist.linear.x = self._ekf.linear_velocity
        message.twist.twist.angular.z = self._ekf.angular_velocity
        self._odometry_publisher.publish(message)

    def _on_scan(self, message):
        time = seconds_from(message.header.stamp)
        if self._filter_time is None:
            return
        if self._map_time is not None:
            if time - self._map_time < self._map_period * PERIOD_TOLERANCE:
                return
        self._map_time = time
        readings = [
            RangeReading(message.angle_min + index * message.angle_increment, distance)
            for index, distance in enumerate(message.ranges)
        ]
        peers = self._peers.moving(MOVING_PHASES, self._peer_timeout)
        fresh = self._map.integrate_scan(self._ekf.pose, self._sensor_offset, readings, peers)
        if fresh:
            self._publish_cells(fresh, message.header.stamp)

    def _publish_cells(self, cells, stamp):
        message = MapUpdate()
        message.header.stamp = stamp
        message.header.frame_id = 'map'
        message.robot_id = self.robot_id
        message.source = MapUpdate.SOURCE_SENSOR
        message.resolution = self._resolution
        message.cells = [GridCell(x=x, y=y, log_odds=v) for (x, y), v in sorted(cells.items())]
        self._map_publisher.publish(message)

    def _on_map_update(self, message):
        if message.robot_id != self.robot_id and message.source == MapUpdate.SOURCE_SENSOR:
            self._map.merge({(cell.x, cell.y): cell.log_odds for cell in message.cells})


def main():
    run_node(PerceptionNode)
