import rclpy
from arm_msgs.msg import ArmJoints
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.task import Future
from std_msgs.msg import String

from my_interfaces.msg import ArmState


class ArmController(Node):
    def __init__(self):
        super().__init__("arm_controller")

        ready_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        self.arm_state_publisher = self.create_publisher(
            ArmState, "/arm_controller/state", ready_qos
        )

        self.position_arm_publisher = self.create_publisher(
            ArmJoints, "/arm6_joints", 10
        )

        self.at_destination_subscription = self.create_subscription(
            String, "/robot_arrived", self.arm_instruction_callback, 10
        )

        self.drop_instruction_subscription = self.create_subscription(
            String, "/arm_instruction", self.arm_instruction_callback, 10
        )

        self._arm_connected_once = False
        self._is_moving = False
        self.publish_arm_state(ArmState.INITIALIZING)
        self.ARM_MOVE_TIME_MS = 1500
        self.ARM_SETTLE_TIME_MS = 500

    def arm_instruction_callback(self, instruction: String):
        executor = self.executor

        if executor is None:
            self.get_logger().error("No executor available")
            return

        if instruction.data == "drop":
            if self._arm_state != ArmState.HOLDING_BLOCK:
                return

            self.publish_arm_state(
                ArmState.DROPPING_BLOCK
            )  # publish immediately to guard UI
            executor.create_task(self.drop_block)
        elif instruction.data == "grab":
            if self._arm_state != ArmState.IN_VIEWING_POSITION:
                return

            self.publish_arm_state(
                ArmState.GRABBING_BLOCK
            )  # publish immediately to guard UI
            executor.create_task(self.grab_block)
        else:
            self.get_logger().warn(
                f"Unexpected Arm Instruction Received: {instruction.data}"
            )
            return

    def publish_arm_state(self, state: int):
        self._arm_state = state
        self.arm_state_publisher.publish(ArmState(state=state))

    async def grab_block(self):
        try:
            # reach
            position = self.stretch_arm_position()
            position.joint6 = 60
            await self.move_arm(position, ArmState.GRABBING_BLOCK)

            # grab
            position = self.stretch_arm_position()
            position.joint6 = 170
            await self.move_arm(position, ArmState.GRABBING_BLOCK, 500)

            # hold up
            position.joint1 = 90
            position.joint2 = 90
            position.joint3 = 90
            position.joint4 = 90
            position.joint5 = 90
            await self.move_arm(position, ArmState.GRABBING_BLOCK)

            self.publish_arm_state(ArmState.HOLDING_BLOCK)

        except RuntimeError as e:
            self.get_logger().error(f"Grab failed: {e}")
            self.publish_arm_state(ArmState.ERROR)

    async def drop_block(self):
        try:
            # position for drop
            position = self.drop_arm_position()
            position.joint6 = 170
            await self.move_arm(position, ArmState.DROPPING_BLOCK)

            # open gripper to drop
            position.joint6 = 60
            await self.move_arm(position, ArmState.DROPPING_BLOCK, 500)

            # move up and around block (to not hit it)
            position.joint2 = 90
            await self.move_arm(position, ArmState.DROPPING_BLOCK, 1000)
            await self.move_to_viewing_position()

        except RuntimeError as e:
            self.get_logger().error(f"Drop failed: {e}")
            self.publish_arm_state(ArmState.ERROR)

    async def move_arm(
        self, position: ArmJoints, state: int, time_ms: int | None = None
    ):
        if self._is_moving:
            raise RuntimeError("Arm movement already in progress")

        if time_ms is None:
            time_ms = self.ARM_MOVE_TIME_MS

        self._is_moving = True

        try:
            while self.position_arm_publisher.get_subscription_count() == 0:
                if self._arm_connected_once:
                    raise RuntimeError("Arm subscriber disconnected")
                else:
                    self.publish_arm_state(ArmState.INITIALIZING)
                    await self.ros_sleep(0.125)

            self._arm_connected_once = True
            self.publish_arm_state(state)

            position.time = time_ms
            self.position_arm_publisher.publish(position)

            await self.ros_sleep(float((time_ms + self.ARM_SETTLE_TIME_MS) / 1000.0))

            if self.position_arm_publisher.get_subscription_count() == 0:
                raise RuntimeError("Arm subscriber disconnected")

        finally:
            self._is_moving = False

    async def move_to_viewing_position(self):
        try:
            # Other maybe? ros2 topic pub /arm6_joints arm_msgs/msg/ArmJoints
            #  {"joint1: 90, joint2: -10, joint3: 0, joint4: 160, joint5: 90, joint6: 90, time: 1500"} --once
            position = ArmJoints()
            position.joint1 = 90
            position.joint2 = 75
            position.joint3 = -55
            position.joint4 = 125
            position.joint5 = 90
            position.joint6 = 90

            await self.move_arm(position, ArmState.MOVING_TO_VIEWING_POSITION)
            self.publish_arm_state(ArmState.IN_VIEWING_POSITION)

        except RuntimeError as e:
            self.get_logger().error(f"Move to Position failed: {e}")
            self.publish_arm_state(ArmState.ERROR)

    def stretch_arm_position(self) -> ArmJoints:
        position = ArmJoints()
        position.joint1 = 90
        position.joint2 = -10
        position.joint3 = 85
        position.joint4 = 60
        position.joint5 = 90
        return position

    def drop_arm_position(self) -> ArmJoints:
        position = ArmJoints()
        position.joint1 = 0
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
    executor.create_task(node.move_to_viewing_position)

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
