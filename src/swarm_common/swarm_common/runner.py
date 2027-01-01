import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor

try:
    from rclpy.experimental import EventsExecutor as PreferredExecutor
except ImportError:
    PreferredExecutor = SingleThreadedExecutor


def run_node(factory):
    rclpy.init()
    node = factory()
    executor = PreferredExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
