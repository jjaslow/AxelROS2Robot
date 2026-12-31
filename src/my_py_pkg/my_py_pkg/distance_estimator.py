import math
from collections import deque

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from my_interfaces.msg import BlockDetection


class DistanceEstimator(Node):
    def __init__(self):
        super().__init__("distance_estimator")

        self.declare_parameter("block_width_inches", 1.0)
        self.block_width_inches: float = (
            self.get_parameter("block_width_inches").get_parameter_value().double_value
        )

        self.FOCAL_LENGTH = 481.803

        self.subscription = self.create_subscription(
            BlockDetection,
            "/block_detector/detection",
            self.block_message_callback,
            10,
        )

        self._publisher = self.create_publisher(
            PointStamped, "/block_detector/distance_estimation", 10
        )

        self.buffer_len: int = 10
        self.last_ten_horizontal_errors: deque[int] = deque(maxlen=self.buffer_len)
        self.last_ten_distance: deque[float] = deque(maxlen=self.buffer_len)

        self.get_logger().info(
            "Node initialized. Subscribed to /block_detector/detection and publishing to /block_detector/distance_estimation."
        )

    def block_message_callback(self, msg: BlockDetection):
        # time = msg.header.stamp

        if msg.error:
            self.get_logger().warn(
                "Detection error occurred, cannot estimate distance."
            )
            self.publish_invalid_distance(msg.header)
            return

        new_horizontal_error = (msg.image_width // 2) - msg.block_center_x

        if not self.last_ten_horizontal_errors:  # first entry
            self.last_ten_horizontal_errors = deque(
                [new_horizontal_error] * self.buffer_len, maxlen=self.buffer_len
            )
        else:
            self.last_ten_horizontal_errors.append(new_horizontal_error)

        average_horizontal_error = (
            sum(self.last_ten_horizontal_errors) / self.buffer_len
        )

        new_distance = self.estimate_distance_meters(msg.block_width)

        if not self.last_ten_distance:  # first entry
            self.last_ten_distance = deque(
                [new_distance] * self.buffer_len, maxlen=self.buffer_len
            )
        else:
            self.last_ten_distance.append(new_distance)

        average_distance = sum(self.last_ten_distance) / self.buffer_len

        if msg.detected is False:
            # rotate right
            self.publish_distance(0.0, -1.0, msg.header)
            return

        if abs(average_horizontal_error) > 20:
            # rotate towards
            self.publish_distance(0.0, average_horizontal_error, msg.header)
            return

        if not math.isfinite(average_distance) or average_distance <= 0.0:
            # self.get_logger().warn("Distance estimation failed.")
            self.publish_invalid_distance(msg.header)
            return

        self.publish_distance(average_distance, 0.0, msg.header)

    def estimate_distance_meters(self, block_width_in_pixels) -> float:
        if block_width_in_pixels <= 0:
            return 0

        block_width_meters = self.block_width_inches * 0.0254
        distance: float = (
            block_width_meters * self.FOCAL_LENGTH
        ) / block_width_in_pixels
        return distance

    def publish_invalid_distance(self, header):
        self.publish_distance(0.0, 0.0, header)

    def publish_distance(self, distance: float, rotation: float, header):
        distance_msg = PointStamped()
        distance_msg.header = header
        distance_msg.point.x = 0.0
        distance_msg.point.y = float(rotation)
        distance_msg.point.z = float(distance)
        self._publisher.publish(distance_msg)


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
