import math
import time

import rclpy
from geometry_msgs.msg import PointStamped, Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import String

from my_interfaces.msg import ArmState


class MoveRobot(Node):
    def __init__(self):
        super().__init__("move_robot")

        self.subscription = self.create_subscription(
            PointStamped,
            "/block_detector/distance_estimation",
            self.block_distance_callback,
            10,
        )

        self._publisher = self.create_publisher(Twist, "/cmd_vel", 10)

        self.at_destination_publisher = self.create_publisher(
            String, "/robot_arrived", 10
        )

        ready_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.arm_state_subscription = self.create_subscription(
            ArmState,
            "/arm_controller/state",
            self.arm_state_callback,
            ready_qos,
        )

        self.declare_parameter("target_distance_inches", 5.75)
        self.declare_parameter("distance_tolerance_inches", 0.125)
        self.declare_parameter("linear_speed", 0.1)
        self.declare_parameter("angular_speed", 0.35)

        self.target_distance_inches: float = (
            self.get_parameter("target_distance_inches")
            .get_parameter_value()
            .double_value
        )
        self.distance_tolerance_inches: float = (
            self.get_parameter("distance_tolerance_inches")
            .get_parameter_value()
            .double_value
        )
        self.linear_speed: float = (
            self.get_parameter("linear_speed").get_parameter_value().double_value
        )
        self.angular_speed: float = (
            self.get_parameter("angular_speed").get_parameter_value().double_value
        )

        self._last_watchdog_time_stamp: Time = self.get_clock().now()
        self._arrived = False
        self._arm_state = ArmState.UNKNOWN

        self.angular_kp = 0.002
        self.search_angular_speed = 0.15
        self.linear_kp = 0.5

        self._last_stable_time: Time | None = None
        self.TARGET_STABILITY_SECONDS = 0.5

        self._timer = self.create_timer(0.1, self.watchDog_timer_callback)

        self.get_logger().info(
            "Node initialized. Subscribed to /block_detector/distance_estimation and publishing to /cmd_vel."
        )

    def arm_state_callback(self, msg: ArmState):
        if msg.state == self._arm_state:
            return

        self._arm_state = msg.state
        self._last_stable_time = None

        if self._arm_state != ArmState.IN_VIEWING_POSITION:
            self._publisher.publish(Twist())
        if self._arm_state == ArmState.IN_VIEWING_POSITION:
            self._arrived = False

    def block_distance_callback(self, msg: PointStamped):
        self._last_watchdog_time_stamp = self.get_clock().now()

        if self._arm_state != ArmState.IN_VIEWING_POSITION:
            self._publisher.publish(Twist())
            return

        if self._arrived:
            self._publisher.publish(Twist())
            return

        twist_msg = Twist()

        rotation = msg.point.y
        distance = msg.point.z
        deadzone_max = (
            self.target_distance_inches + self.distance_tolerance_inches
        ) * 0.0254
        deadzone_min = (
            self.target_distance_inches - self.distance_tolerance_inches
        ) * 0.0254

        # Process the distance estimation message and control robot movement
        if not math.isfinite(rotation) or not math.isfinite(distance):
            self._last_stable_time = None

        elif rotation == -1.0:
            # Searching for a missing block
            twist_msg.angular.z = -self.search_angular_speed
            self._last_stable_time = None

        elif rotation != 0.0:
            # Proportional alignment
            twist_msg.angular.z = self.clamp(
                rotation * self.angular_kp,
                -self.angular_speed,
                self.angular_speed,
            )
            self._last_stable_time = None

        elif distance <= 0.0:
            # Invalid distance
            self._last_stable_time = None

        elif distance > deadzone_max or distance < deadzone_min:
            target_distance = self.target_distance_inches * 0.0254
            distance_error = distance - target_distance

            twist_msg.linear.x = self.clamp(
                distance_error * self.linear_kp,
                -self.linear_speed,
                self.linear_speed,
            )

            self._last_stable_time = None

        else:
            # Stop if the block is at the desired distance
            now = self.get_clock().now()

            if self._last_stable_time is None:
                self._last_stable_time = now

            elapsed_seconds = (now - self._last_stable_time).nanoseconds / 1_000_000_000

            if elapsed_seconds >= self.TARGET_STABILITY_SECONDS:
                self._arrived = True
                self._publisher.publish(
                    Twist()
                )  # publish a bit earlier as extra safety
                self.at_destination_publisher.publish(String(data="grab"))
                return

        self._publisher.publish(twist_msg)

    def watchDog_timer_callback(self):
        now = self.get_clock().now()
        if (
            now - self._last_watchdog_time_stamp
        ).nanoseconds > 500_000_000:  # .5 second
            self.get_logger().warn(
                "No distance estimation message received for over .5 second. Stopping the robot.",
                throttle_duration_sec=2.0,
            )
            twist_msg = Twist()
            self._publisher.publish(twist_msg)
            self._last_stable_time = None

    @staticmethod
    def clamp(value: float, minimum: float, maximum: float) -> float:
        return max(minimum, min(maximum, value))


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = MoveRobot()

    try:
        rclpy.spin(node)

    except (KeyboardInterrupt, ExternalShutdownException):
        pass

    finally:
        if node is not None:
            if rclpy.ok():
                node.get_logger().info("Stopping robot before shutdown")

                # Send several stop commands before destroying the node
                for _ in range(5):
                    node._publisher.publish(Twist())
                    time.sleep(0.1)

            node.destroy_node()

        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
