import rclpy
from geometry_msgs.msg import Vector3
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from my_interfaces.msg import BlockDetection


class DistanceEstimator(Node):
    def __init__(self):
        super().__init__("distance_estimator")

        self.subscription = self.create_subscription(
            BlockDetection,
            "/block_detector/detection",
            self.block_message_callback,
            10,
        )

        # will be distance (ultimately in XZ, but just Z for now) info
        self._publisher = self.create_publisher(
            Vector3, "/block_detector/distance_estimation", 10
        )

    def block_message_callback(self, msg):
        # Process the block detection message and estimate distance
        pass


def main(args=None):
    rclpy.init(args=args)
    node = DistanceEstimator()

    try:
        rclpy.spin(node)

    except (KeyboardInterrupt, ExternalShutdownException):
        pass

    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
