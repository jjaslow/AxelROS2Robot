import rclpy
from geometry_msgs.msg import Twist, Vector3
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class MoveRobot(Node):
    def __init__(self):
        super().__init__("move_robot")

        self.subscription = self.create_subscription(
            Vector3,
            "/block_detector/distance_estimation",
            self.block_distance_callback,
            10,
        )

        self._publisher = self.create_publisher(Twist, "/cmd_vel", 10)

    def block_distance_callback(self, msg):
        # Process the distance estimation message and control robot movement
        pass


def main(args=None):
    rclpy.init(args=args)
    node = MoveRobot()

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
