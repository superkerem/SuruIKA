import math

from nav_msgs.msg import Path
from rclpy.parameter import Parameter
from std_msgs.msg import Bool
from swarm_common.node import SwarmNode, pose_from_message, seconds_from, stamped_pose
from swarm_common.runner import run_node
from swarm_common.types import EventKind, LeadershipTracker, MissionPhase, Pose2D

from swarm_planning.route_manager import PlanningSettings, RouteManager

PLANNING_PHASES = frozenset({MissionPhase.NAVIGATING, MissionPhase.REPLANNING})


class PlanningNode(SwarmNode):
    def __init__(self):
        super().__init__('planning_node')
        self._settings = PlanningSettings(
            arena_size=self.read_profiled('arena_size'),
            grid_resolution=self.read('grid_resolution'),
            inflation_radius=self.read('inflation_radius'),
            relaxed_inflation_radius=self.read('relaxed_inflation_radius'),
            path_deviation_threshold=self.read('path_deviation_threshold'),
            retry_period=self.read('replan_retry_period'),
        )
        self._routes = RouteManager(self._settings)
        self._forced_algorithm = self.read('planner_algorithm', Parameter.Type.STRING)
        self._station_normal = math.radians(self.read('station.normal_deg'))
        self._standoff = self.read('station.standoff_distance')
        self._leadership = LeadershipTracker()
        self._phase = MissionPhase.IDLE
        self._position = None

        self._path_publisher = self.publish_to('/swarm/path')
        self._event_publisher = self.publish_to('/swarm/events')
        self._active_publisher = self.publish_to('planning_active')
        self.listen_to('odom', self._on_odometry)
        self.listen_to('mission_state', self._on_mission_state)
        self.listen_to('/mission/target', self._on_target)
        self.listen_to('/swarm/leader', self._on_leader)
        self.listen_to('/swarm/map_updates', self._on_map_update)
        self.listen_to('/swarm/events', self._on_event)
        self.listen_to('/mission/reset', self._on_reset)
        self.every(self.read('planning_rate_hz'), self._tick)

    def _on_reset(self, _):
        self._routes = RouteManager(self._settings)
        self._leadership.clear()
        self._phase = MissionPhase.IDLE
        self._publish_path(())

    def _on_odometry(self, message):
        self._position = pose_from_message(message.pose.pose).point

    def _on_mission_state(self, message):
        self._phase = MissionPhase(message.value)
        self._refresh_leadership()

    def _on_target(self, message):
        goal = (
            message.position.x + math.cos(self._station_normal) * self._standoff,
            message.position.y + math.sin(self._station_normal) * self._standoff,
        )
        self._routes.set_mission(self._forced_algorithm or message.algorithm, goal)

    def _on_leader(self, message):
        self._leadership.announce(
            message.leader_id, message.epoch, message.priority_score, seconds_from(message.stamp)
        )
        self._refresh_leadership()

    def _refresh_leadership(self):
        leads = self._leadership.leader_id == self.robot_id
        self._routes.set_leadership(leads and self._phase in PLANNING_PHASES)

    def _on_map_update(self, message):
        virtual = message.source == message.SOURCE_LOCAL_MINIMUM
        self._routes.add_obstacles([(cell.x, cell.y) for cell in message.cells], virtual)

    def _on_event(self, message):
        if message.type == EventKind.LOCAL_MINIMUM and message.reporter_id == self.robot_id:
            self._routes.report_local_minimum()

    def _tick(self):
        if self._position is None or self._routes.due_trigger(self._position, self.now()) is None:
            return
        self._active_publisher.publish(Bool(data=True))
        report = self._routes.plan(self._position, self.now())
        if report.succeeded:
            self._publish_path(report.points)
        self._publish_report(report)
        self._active_publisher.publish(Bool(data=not report.succeeded))

    def _publish_path(self, points):
        message = Path()
        message.header.stamp = self.stamp()
        message.header.frame_id = 'map'
        message.poses = [stamped_pose(Pose2D(x, y), message.header.stamp) for x, y in points]
        self._path_publisher.publish(message)

    def _publish_report(self, report):
        kind = EventKind.PATH_PLANNED if report.initial else EventKind.REPLANNED
        if not report.succeeded:
            kind = EventKind.PLANNING_FAILED
        algorithm = self._routes.algorithm
        self._event_publisher.publish(
            self.event(
                kind,
                self.robot_id,
                self._leadership.epoch,
                trigger=int(report.trigger),
                algorithm=algorithm,
                duration_ms=report.duration_ms,
                detail=f'expansions={report.expansions}',
            )
        )
        self.get_logger().info(
            f'{kind.name} algorithm={algorithm} trigger={report.trigger.name} '
            f'duration={report.duration_ms:.2f}ms expansions={report.expansions}'
        )


def main():
    run_node(PlanningNode)
