import math

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from swarm_common.node import PeerPoses, SwarmNode, message_from_pose
from swarm_common.runner import run_node
from swarm_common.types import LeadershipTracker, MissionPhase, Pose2D
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from swarm_ground_station.scene import SharedMapImage, describe_robot

BODY_SIZE = (0.20, 0.15, 0.10)
STATION_COLOUR = (0.10, 0.60, 0.25)
LEADER_COLOUR = (0.95, 0.70, 0.10)
LABEL_COLOUR = (0.05, 0.05, 0.05)
STATION_THICKNESS = 0.1
STATION_HEIGHT = 0.5
LEADER_RING_RATIO = 0.05
HEADING_LENGTH_RATIO = 0.05
HEADING_WIDTH_RATIO = 0.012
LABEL_HEIGHT = 0.30
LABEL_SIZE_RATIO = 0.018


class DisplayNode(SwarmNode):
    def __init__(self):
        super().__init__('display_node')
        arena_size = self.read_profiled('arena_size')
        self._station = Pose2D(
            self.read('station_x'),
            self.read('station_y'),
            math.radians(self.read('station.normal_deg')),
        )
        self._station_width = self.read(f'station.width_{self.profile}')
        self._label_size = arena_size * LABEL_SIZE_RATIO
        self._ring_diameter = arena_size * LEADER_RING_RATIO
        self._heading_size = (
            arena_size * HEADING_LENGTH_RATIO,
            arena_size * HEADING_WIDTH_RATIO,
            BODY_SIZE[2],
        )
        self._image = SharedMapImage(arena_size, self.read('grid_resolution'))
        self._leadership = LeadershipTracker()
        self._robots = PeerPoses(self)
        self._transforms = TransformBroadcaster(self)
        self._static_transforms = StaticTransformBroadcaster(self)

        self._map_publisher = self.publish_to('/ground_station/map')
        self._marker_publisher = self.publish_to('/ground_station/markers')
        self.listen_to('/swarm/map_updates', self._on_map_update)
        self.listen_to('/swarm/leader', self._on_leader)
        self.listen_to('/mission/reset', self._on_reset)
        self.every(self.read('ground_station.marker_rate_hz'), self._publish_markers)
        self.every(self.read('ground_station.map_rate_hz'), self._publish_map)
        self._anchor_map_frame()

    def _anchor_map_frame(self):
        anchor = TransformStamped()
        anchor.header.frame_id = 'map'
        anchor.child_frame_id = 'station'
        anchor.transform.translation.x = self._station.x
        anchor.transform.translation.y = self._station.y
        anchor.transform.rotation = message_from_pose(self._station).orientation
        self._static_transforms.sendTransform(anchor)

    def _on_map_update(self, message):
        if message.source == message.SOURCE_SENSOR:
            self._image.add([(cell.x, cell.y) for cell in message.cells])

    def _on_leader(self, message):
        self._leadership.announce(
            message.leader_id, message.epoch, message.priority_score, self.now()
        )

    def _on_reset(self, _):
        self._image.clear()
        self._leadership.clear()

    def _publish_map(self):
        if not self._image.changed:
            return
        message = OccupancyGrid()
        message.header.stamp = self.stamp()
        message.header.frame_id = 'map'
        message.info.resolution = self._image.resolution
        message.info.width = message.info.height = self._image.width
        message.info.origin.position.x = message.info.origin.position.y = self._image.origin
        message.info.origin.orientation.w = 1.0
        message.data = self._image.cells
        self._map_publisher.publish(message)
        self._image.changed = False

    def _publish_markers(self):
        markers = [self._station_marker()]
        phases = self._robots.phases()
        for robot_id, pose in self._robots.all().items():
            markers += self._robot_markers(robot_id, pose, MissionPhase(phases[robot_id]))
            self._send_transform(robot_id, pose)
        self._marker_publisher.publish(MarkerArray(markers=markers))

    def _send_transform(self, robot_id, pose):
        transform = TransformStamped()
        transform.header.stamp = self.stamp()
        transform.header.frame_id = 'map'
        transform.child_frame_id = f'robot_{robot_id}/base_link'
        transform.transform.translation.x = pose.x
        transform.transform.translation.y = pose.y
        transform.transform.rotation = message_from_pose(pose).orientation
        self._transforms.sendTransform(transform)

    def _robot_markers(self, robot_id, pose, phase):
        leads = self._leadership.leader_id == robot_id and phase is not MissionPhase.COMPLETED
        appearance = describe_robot(robot_id, phase, leads)
        body = self._marker('body', robot_id, Marker.CUBE, pose, appearance.colour)
        body.scale.x, body.scale.y, body.scale.z = BODY_SIZE
        body.pose.position.z = BODY_SIZE[2] / 2.0
        heading = self._marker('heading', robot_id, Marker.ARROW, pose, appearance.colour)
        heading.scale.x, heading.scale.y, heading.scale.z = self._heading_size
        heading.pose.position.z = BODY_SIZE[2]
        label = self._marker('label', robot_id, Marker.TEXT_VIEW_FACING, pose, LABEL_COLOUR)
        label.text = appearance.label
        label.scale.z = self._label_size
        label.pose.position.y += 2.6 * self._label_size
        label.pose.position.z = LABEL_HEIGHT
        ring = self._marker('leader', robot_id, Marker.CYLINDER, pose, LEADER_COLOUR)
        ring.scale.x = ring.scale.y = self._ring_diameter
        ring.scale.z = 0.01
        ring.action = Marker.ADD if leads else Marker.DELETE
        return [body, heading, label, ring]

    def _station_marker(self):
        centre = Pose2D(
            self._station.x - math.cos(self._station.yaw) * STATION_THICKNESS / 2.0,
            self._station.y - math.sin(self._station.yaw) * STATION_THICKNESS / 2.0,
            self._station.yaw,
        )
        marker = self._marker('station', 0, Marker.CUBE, centre, STATION_COLOUR)
        marker.scale.x, marker.scale.y = STATION_THICKNESS, self._station_width
        marker.scale.z = STATION_HEIGHT
        return marker

    def _marker(self, namespace, identifier, kind, pose, colour):
        marker = Marker(ns=namespace, id=identifier, type=kind, action=Marker.ADD)
        marker.header.frame_id = 'map'
        marker.pose = message_from_pose(pose)
        marker.color.r, marker.color.g, marker.color.b = colour
        marker.color.a = 1.0
        return marker


def main():
    run_node(DisplayNode)
