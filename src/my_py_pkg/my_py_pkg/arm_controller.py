import rclpy
from arm_msgs.msg import ArmJoints
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.task import Future
from std_msgs.msg import Bool


class ArmController(Node):
    def __init__(self):
        super().__init__("arm_controller")

        ready_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        self.arm_ready_publisher = self.create_publisher(
            Bool, "/arm_controller/ready", ready_qos
        )

        self.arm_holding_publisher = self.create_publisher(
            Bool, "/arm_controller/holding", ready_qos
        )

        self.position_arm_publisher = self.create_publisher(
            ArmJoints, "/arm6_joints", 10
        )

        self._is_moving = False
        self.ARM_MOVE_TIME_MS = 1500
        self.ARM_SETTLE_TIME_MS = 500

    async def grab_block(self):
        # reach
        position = self.stretch_arm_position()
        position.joint6 = 60
        await self.move_arm(position, False)

        # grab
        position = self.stretch_arm_position()
        position.joint6 = 170
        await self.move_arm(position, False)

        # TODO move to some holding position. need new arm position
        await self.move_arm(position, False)

        self.publish_arm_holding(True)

    async def drop_block(self):
        # position for drop
        # TODO: finalize drop position
        position = ArmJoints()
        await self.move_arm(position, False)

        # TODO: open gripper to drop
        position.joint6 = 60
        await self.move_arm(position, False)

        # TODO: might need to move up and around block (to not hit it)
        await self.viewing_arm_position()

        self.publish_arm_holding(False)

    async def move_arm(self, position: ArmJoints, is_home: bool):
        if self._is_moving:
            self.get_logger().warn("Arm movement already in progress")
            return

        self._is_moving = True

        try:
            self.publish_arm_ready(False)

            while self.position_arm_publisher.get_subscription_count() == 0:
                await self.ros_sleep(0.125)

            position.time = self.ARM_MOVE_TIME_MS
            self.position_arm_publisher.publish(position)

            await self.ros_sleep(
                float((self.ARM_MOVE_TIME_MS + self.ARM_SETTLE_TIME_MS) / 1000.0)
            )

            if self.position_arm_publisher.get_subscription_count() == 0:
                raise RuntimeError("Arm subscriber disconnected")

            self.publish_arm_ready(is_home)

        finally:
            self._is_moving = False

    def publish_arm_ready(self, ready: bool):
        msg = Bool()
        msg.data = ready
        self.arm_ready_publisher.publish(msg)

    def publish_arm_holding(self, holding: bool):
        msg = Bool()
        msg.data = holding
        self.arm_holding_publisher.publish(msg)

    async def viewing_arm_position(self):
        # Other maybe? ros2 topic pub /arm6_joints arm_msgs/msg/ArmJoints
        #  {"joint1: 90, joint2: -10, joint3: 0, joint4: 160, joint5: 90, joint6: 90, time: 1500"} --once
        position = ArmJoints()
        position.joint1 = 90
        position.joint2 = 75
        position.joint3 = -55
        position.joint4 = 125
        position.joint5 = 90
        position.joint6 = 90

        await self.move_arm(position, True)

    def stretch_arm_position(self) -> ArmJoints:
        position = ArmJoints()
        position.joint1 = 90
        position.joint2 = -10
        position.joint3 = 85
        position.joint4 = 60
        position.joint5 = 90
        return position

    async def ros_sleep(self, seconds: float):
        """Non-blocking sleep using a ROS 2 one-shot timer and Future."""
        future = Future()

        def _on_done():
            timer.cancel()
            if not future.done():
                future.set_result(None)

        timer = self.create_timer(seconds, _on_done)

        try:
            await future
        finally:
            self.destroy_timer(timer)


def main(args=None):
    rclpy.init(args=args)
    node = ArmController()

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.create_task(node.viewing_arm_position)

    try:
        executor.spin()

    except (KeyboardInterrupt, ExternalShutdownException):
        pass

    finally:
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
