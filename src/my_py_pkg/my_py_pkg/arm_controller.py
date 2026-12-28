from collections.abc import Callable

import rclpy
from arm_msgs.msg import ArmJoints
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.timer import Timer
from std_msgs.msg import Bool


class ArmController(Node):
    def __init__(self):
        super().__init__("arm_controller")

        ready_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        self.arm_ready_publisher = self.create_publisher(
            Bool, "/arm_controller/ready", ready_qos
        )

        self.position_arm_publisher = self.create_publisher(
            ArmJoints, "/arm6_joints", 10
        )

        self._is_moving = False
        self.ARM_MOVE_TIME_MS = 1500
        self.ARM_SETTLE_TIME_MS = 500
        self.default_arm_position()

    def default_arm_position(self):
        # Other maybe? ros2 topic pub /arm6_joints arm_msgs/msg/ArmJoints
        #  {"joint1: 90, joint2: -10, joint3: 0, joint4: 160, joint5: 90, joint6: 90, time: 1500"} --once
        position = ArmJoints()
        position.joint1 = 90
        position.joint2 = 75
        position.joint3 = -55
        position.joint4 = 125
        position.joint5 = 90
        position.joint6 = 90

        self.move_arm(position, True)

    def stretch_arm_position(self) -> ArmJoints:
        position = ArmJoints()
        position.joint1 = 90
        position.joint2 = -10
        position.joint3 = 85
        position.joint4 = 60
        position.joint5 = 90
        return position

    def reach_arm_position(self):
        position = self.stretch_arm_position()
        position.joint6 = 60

        self.move_arm(position, False)

    def grab_arm_position(self):
        position = self.stretch_arm_position()
        position.joint6 = 170

        self.move_arm(position, False)

    def drop_arm_position(self):
        # TODO: finalize drop position
        position = ArmJoints()
        self.move_arm(position, False)

        # TODO: open gripper to drop position
        self.move_arm(position, False)

        self.default_arm_position()

    def move_arm(self, position: ArmJoints, home: bool):
        if self._is_moving:
            self.get_logger().warn("Arm movement already in progress")
            return

        self._is_moving = True

        self.publish_ready(False)

        position.time = self.ARM_MOVE_TIME_MS

        self._move_timer = self.create_timer(
            0.125,
            lambda: self.arm_callback(
                self._move_timer, lambda: self.do_move_arm(position, home)
            ),
        )

    def do_move_arm(self, position: ArmJoints, home: bool):
        self.position_arm_publisher.publish(position)

        self._moved_timer = self.create_timer(
            (self.ARM_MOVE_TIME_MS + self.ARM_SETTLE_TIME_MS) / 1000.0,
            lambda: self.arm_callback(
                self._moved_timer, lambda: self.arm_movement_complete(home)
            ),
        )

    def arm_callback(self, timer: Timer, callback: Callable[[], None]):
        if self.position_arm_publisher.get_subscription_count() == 0:
            return

        self.destroy_timer(timer)
        callback()

    def arm_movement_complete(self, home: bool):
        self._is_moving = False
        self.publish_ready(home)

    def publish_ready(self, ready: bool):
        msg = Bool()
        msg.data = ready
        self.arm_ready_publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ArmController()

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
