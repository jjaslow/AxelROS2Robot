import rclpy
from geometry_msgs.msg import PointStamped, Twist
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time


class MoveRobot(Node):
    def __init__(self):
        super().__init__("move_robot")

        self.subscription = self.create_subscription(
            PointStamped,
            "/block_detector/distance_estimation",
            self.block_distance_callback,
            10,
        )

        self._last_time_stamp: Time = self.get_clock().now()

        self._publisher = self.create_publisher(Twist, "/cmd_vel", 10)
        self._timer = self.create_timer(0.1, self.watchDog_timer_callback)

    def block_distance_callback(self, msg: PointStamped):
        self._last_time_stamp = self.get_clock().now()

        twist_msg = Twist()

        # Process the distance estimation message and control robot movement
        if msg.point.z > 0:
            twist_msg.linear.x = 0.05  # Move forward at 0.05 m/s

        self._publisher.publish(twist_msg)

    def watchDog_timer_callback(self):
        now = self.get_clock().now()
        if (now - self._last_time_stamp).nanoseconds > 500_000_000:  # .5 second
            self.get_logger().warn(
                "No distance estimation message received for over .5 second. Stopping the robot."
            )
            twist_msg = Twist()
            self._publisher.publish(twist_msg)


def main(args=None):
    rclpy.init(args=args)
    node = MoveRobot()

    try:
        rclpy.spin(node)

    except (KeyboardInterrupt, ExternalShutdownException):
        pass

    finally:
        # Stop the robot by publishing a zero Twist message
        if node is not None:
            twist_msg = Twist()
            node._publisher.publish(twist_msg)
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
