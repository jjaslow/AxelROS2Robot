import cv2
import numpy as np
import rclpy
from arm_msgs.msg import ArmJoints
from cv_bridge import CvBridge, CvBridgeError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from my_interfaces.msg import BlockDetection


class BlockDetector(Node):
    def __init__(self):
        super().__init__("block_detector")

        self.default_arm_position()

        self.bridge = CvBridge()
        self.latest_frame = None
        self.latest_result = None
        self.target_color_name = "Red"
        self.target_color_value = (0, 0, 255)

        self.image_subscription = self.create_subscription(
            Image,
            "/camera/color/image_raw",
            self.image_callback,
            qos_profile_sensor_data,
        )

        self.color_subscription = self.create_subscription(
            String,
            "/block_detector/target_color",
            self.target_color_callback,
            10,
        )

        self.block_detected_publisher = self.create_publisher(
            BlockDetection, "/block_detector/detection", 10
        )

        # Run GUI updates safely on a 30Hz timer instead of inside the callback
        self.timer = self.create_timer(0.033, self.gui_loop)

        self.get_logger().info(
            "Node initialized. Subscribed to /camera/color/image_raw and publishing to /block_detector/detection."
        )

    def target_color_callback(self, msg: String):
        self.target_color_name = msg.data.lower()
        self.get_logger().info(f"Target color set to: {self.target_color_name}")

        if self.target_color_name is None or self.target_color_name.lower() == "none":
            self.target_color_value = None
        elif self.target_color_name.lower() == "red":
            self.target_color_value = (0, 0, 255)  # BGR for red
        elif self.target_color_name.lower() == "green":
            self.target_color_value = (0, 255, 0)  # BGR for green
        elif self.target_color_name.lower() == "blue":
            self.target_color_value = (255, 0, 0)  # BGR for blue
        elif self.target_color_name.lower() == "yellow":
            self.target_color_value = (0, 255, 255)  # BGR for yellow
        else:
            self.get_logger().warn(
                f"Unknown color '{self.target_color_name}' received. No detection will be performed."
            )
            self.target_color_value = None

    def image_callback(self, msg: Image):
        detection_msg = BlockDetection()
        detection_msg.header = msg.header  # copies both stamp and frame_id

        try:
            # Convert the ROS Image message to a CV2 image
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            self.latest_frame = cv_image
            self.latest_result = np.zeros_like(self.latest_frame)

            if self.target_color_value is None:
                detection_msg.error = True
                self.block_detected_publisher.publish(detection_msg)
                return

            # Convert the BGR image to HSV color space for masking
            hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)
            # merged into for loop below to handle red wrap-around
            # lower, upper = self.get_hsv_limits(self.target_color_value)

            # Create the binary mask (255 = in range, 0 = out of range)
            # mask = cv2.inRange(hsv, lower, upper)  # was the single version, now we handle red wrap-around with multiple ranges
            mask: np.ndarray = np.zeros(hsv.shape[:2], dtype=np.uint8)
            for lower, upper in self.get_hsv_limits(self.target_color_value):
                mask = cv2.bitwise_or(mask, cv2.inRange(hsv, lower, upper))

            # Get the size of the mask
            contours, _ = cv2.findContours(
                mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
            )

            # find the largest contour by area
            largestContour = max(contours, key=cv2.contourArea) if contours else None

            if largestContour is None:  # if no contours
                detection_msg.detected = False
                self.block_detected_publisher.publish(detection_msg)
                return

            bounding_x, bounding_y, bounding_w, bounding_h = cv2.boundingRect(
                largestContour
            )
            largestSize = cv2.contourArea(largestContour)

            # publish the message with the bounding box info
            detection_msg.detected = largestSize > 250
            detection_msg.image_width = msg.width
            detection_msg.image_height = msg.height
            detection_msg.block_width = bounding_w
            detection_msg.block_height = bounding_h
            detection_msg.block_center_x = bounding_x + bounding_w // 2
            detection_msg.block_center_y = bounding_y + bounding_h // 2
            self.block_detected_publisher.publish(detection_msg)

            # Optional: Apply the mask to extract the colored region. Then add the bounding box for display
            result = cv2.bitwise_and(cv_image, cv_image, mask=mask)
            cv2.drawContours(result, [largestContour], 0, (0, 255, 75), 2)
            cv2.rectangle(
                result,
                (bounding_x, bounding_y),
                (bounding_x + bounding_w, bounding_y + bounding_h),
                (0, 215, 215),
                2,
            )
            cv2.putText(
                result,
                f"Size: {bounding_w} X {bounding_h}",
                (bounding_x, bounding_y - 20),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (0, 215, 215),
                1,
            )
            self.latest_result = result

            # self.get_logger().info(f"Largest contour {largestSize}/{bounding_w}/{bounding_h}"
        except CvBridgeError as e:
            self.get_logger().error(f"Error converting image: {e}")
            detection_msg.detected = False
            detection_msg.error = True
            self.block_detected_publisher.publish(detection_msg)
            return

    def gui_loop(self):
        if self.latest_frame is not None:
            # Optional: draw a small white dot at the center pixel being sampled
            display_frame = self.latest_frame.copy()
            h, w, _ = display_frame.shape
            cv2.line(display_frame, (w // 2, 0), (w // 2, h), 2, cv2.LINE_8)
            cv2.line(
                display_frame, ((w // 2) - 20, 0), ((w // 2) - 20, h), 1, cv2.LINE_AA
            )
            cv2.line(
                display_frame, ((w // 2) + 20, 0), ((w // 2) + 20, h), 1, cv2.LINE_AA
            )
            cv2.imshow("Camera Feed", display_frame)
        if self.latest_result is not None:
            cv2.imshow("Mask Result", self.latest_result)

        cv2.waitKey(1)

    def get_hsv_limits(self, bgr_color, h_tol=10, s_tol=175, v_tol=205):
        # 1. Convert single BGR color to a 1x1 pixel array and transform to HSV
        bgr_pixel = np.array([[bgr_color]], dtype=np.uint8)
        hsv_pixel = cv2.cvtColor(bgr_pixel, cv2.COLOR_BGR2HSV)[0][0]

        h, s, v = int(hsv_pixel[0]), int(hsv_pixel[1]), int(hsv_pixel[2])

        # 2. Calculate lower and upper bounds, clamping to valid OpenCV ranges
        # OpenCV Hue is 0-179; Saturation and Value are 0-255

        # Keep min S to avoid washing out into white/gray
        min_s, max_s = max(80, s - s_tol), min(255, s + s_tol)
        # Keep min V around 20-50 to avoid matching pure black shadows
        min_v, max_v = max(50, v - v_tol), min(255, v + v_tol)

        #  3. Handle red wrap-around at 0 / 179
        if h - h_tol < 0:
            return [
                (
                    np.array([0, min_s, min_v], dtype=np.uint8),
                    np.array([h + h_tol, max_s, max_v], dtype=np.uint8),
                ),
                (
                    np.array([180 + (h - h_tol), min_s, min_v], dtype=np.uint8),
                    np.array([179, max_s, max_v], dtype=np.uint8),
                ),
            ]
        if h + h_tol > 179:
            return [
                (
                    np.array([h - h_tol, min_s, min_v], dtype=np.uint8),
                    np.array([179, max_s, max_v], dtype=np.uint8),
                ),
                (
                    np.array([0, min_s, min_v], dtype=np.uint8),
                    np.array([(h + h_tol) - 180, max_s, max_v], dtype=np.uint8),
                ),
            ]

        return [
            (
                np.array([h - h_tol, min_s, min_v], dtype=np.uint8),
                np.array([h + h_tol, max_s, max_v], dtype=np.uint8),
            )
        ]

    def default_arm_position(self):
        # This function can be used to set the arm to a default position if needed
        self.block_arm_publisher = self.create_publisher(ArmJoints, "/arm6_joints", 10)
        self._timer = self.create_timer(5, self.default_arm_position_callback)

    def default_arm_position_callback(self):
        if self.block_arm_publisher.get_subscription_count() == 0:
            self.get_logger().warn("Waiting for arm subscriber")
            return

        position = ArmJoints()
        position.joint1 = 90
        position.joint2 = 75
        position.joint3 = -55
        position.joint4 = 125
        position.joint5 = 90
        position.joint6 = 90
        position.time = 1500
        self.block_arm_publisher.publish(position)
        self._timer.cancel()


def main(args=None):
    rclpy.init(args=args)
    node = BlockDetector()

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        cv2.destroyAllWindows()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

# Node	Input	Output
# Block Detector	Camera image	Block width in pixels, center position, detection status
# Distance Estimator	Block detection, camera calibration	Estimated physical distance
# Movement Controller	Desired distance, measured distance	Robot velocity commands and completion status
# Arm Controller	Requested arm operation	Servo commands and operation status
# Task Coordinator	Status of other nodes	Instructions to movement and arm controllers
