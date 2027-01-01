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

        self.buffer_len: int = 5
        self.horizontal_error_buffer: deque[int] = deque(maxlen=self.buffer_len)
        self.distance_buffer: deque[float] = deque(maxlen=self.buffer_len)

        self.get_logger().info(
            "Node initialized. Subscribed to /block_detector/detection and publishing to /block_detector/distance_estimation."
        )

    def block_message_callback(self, msg: BlockDetection):
        if msg.error:
            self.reset_buffers()
            self.get_logger().warn(
                "Detection error occurred, cannot estimate distance."
            )
            self.publish_invalid_distance(msg.header)
            return

        if msg.detected is False:
            self.reset_buffers()
            # rotate right
            # HACK: we publsh a negative rotation to indicate that the block is not detected, and the robot should rotate right to search for it.
            # for now, since we have a 20px deadband, -1 otherwise wont be sent so we are fine. But best to use a custom message type to indicate this.
            self.publish_distance(0.0, -1.0, msg.header)
            return

        new_horizontal_error = (msg.image_width // 2) - msg.block_center_x
        new_distance = self.estimate_distance_meters(msg.block_width)

        if not math.isfinite(new_distance) or new_distance <= 0.0:
            # self.get_logger().warn("Distance estimation failed.")
            self.reset_buffers()
            self.publish_invalid_distance(msg.header)
            return

        self.horizontal_error_buffer.append(new_horizontal_error)
        self.distance_buffer.append(new_distance)

        average_horizontal_error = sum(self.horizontal_error_buffer) / len(
            self.horizontal_error_buffer
        )
        average_distance = sum(self.distance_buffer) / len(self.distance_buffer)

        if abs(average_horizontal_error) > 20:
            # rotate towards
            self.publish_distance(0.0, average_horizontal_error, msg.header)
            return

        self.publish_distance(average_distance, 0.0, msg.header)

    def reset_buffers(self):
        self.horizontal_error_buffer.clear()
        self.distance_buffer.clear()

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
