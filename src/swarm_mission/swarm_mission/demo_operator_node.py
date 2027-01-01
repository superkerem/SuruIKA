from rclpy.parameter import Parameter
from std_msgs.msg import Header
from swarm_common.node import SwarmNode
from swarm_common.runner import run_node
from swarm_interfaces.msg import MissionTarget


class DemoOperatorNode(SwarmNode):
    def __init__(self):
        super().__init__('demo_operator_node')
        self._team_size = self.read('team_size', Parameter.Type.INTEGER)
        self._algorithm = self.read('algorithm', Parameter.Type.STRING)
        self._target = self.read('target_x'), self.read('target_y')
        self._seen = set()
        self._started = False
        self._target_publisher = self.publish_to('/mission/target')
        self._heartbeat_publisher = self.publish_to('/ground_station/heartbeat')
        self.listen_to('/swarm/heartbeat', lambda message: self._seen.add(message.robot_id))
        self.create_timer(self.read('T_h'), self._tick)

    def _tick(self):
        self._heartbeat_publisher.publish(
            Header(stamp=self.stamp(), frame_id='ground_station')
        )
        if not self._started and len(self._seen) >= self._team_size:
            self._started = True
            self._publish_target()

    def _publish_target(self):
        message = MissionTarget(
            mission_id=1,
            approach_distance=self.read_profiled('approach_distance'),
            algorithm=self._algorithm,
        )
        message.header.stamp = self.stamp()
        message.header.frame_id = 'map'
        message.position.x, message.position.y = self._target
        self._target_publisher.publish(message)
        self.get_logger().info(f'mission started for {self._team_size} robots')


def main():
    run_node(DemoOperatorNode)
