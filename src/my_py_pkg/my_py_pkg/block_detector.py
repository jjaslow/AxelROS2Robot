import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from numpy.typing import NDArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from requests import patch
from sensor_msgs.msg import Image


class BlockDetector(Node):
    def __init__(self):
        super().__init__("block_detector")

        self.bridge = CvBridge()
        self.latest_frame = None
        self.latest_result = None

        self.subscription = self.create_subscription(
            Image,
            "/camera/color/image_raw",
            self.image_callback,
            qos_profile_sensor_data,
        )
        # interface show sensor_msgs/msg/Image

        # Run GUI updates safely on a 30Hz timer instead of inside the callback
        self.timer = self.create_timer(0.033, self.gui_loop)

    def image_callback(self, msg):
        # Print the image width, height and encoding from the message
        # self.get_logger().info(f'Image received: width={msg.width}, height={msg.height}, encoding={msg.encoding}, frameId={msg.header.frame_id}')
        try:
            # Convert the ROS Image message to a CV2 image
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            # Convert the BGR image to HSV color space
            hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)

            # Get the color of the center pixel
            y = msg.height // 2
            x = msg.width // 2
            # we can sample single pixel color
            # center_pixel_color = cv_image[y, x]
            # better to use a sampling of a 5x5 pixel patch around the center pixel
            patch = cv_image[y - 2 : y + 3, x - 2 : x + 3]
            # average color of the patch
            avg_color = np.mean(patch, axis=(0, 1)).astype(np.uint8)

            # Get the HSV limits for the center pixel color
            # merged into for loop below to handle red wrap-around
            # lower, upper = self.get_hsv_limits(avg_color)

            # Create the binary mask (255 = in range, 0 = out of range)
            # mask = cv2.inRange(hsv, lower, upper)  # was the single version, now we handle red wrap-around with multiple ranges
            mask: np.ndarray = np.zeros(hsv.shape[:2], dtype=np.uint8)
            for lower, upper in self.get_hsv_limits(avg_color):
                mask = cv2.bitwise_or(mask, cv2.inRange(hsv, lower, upper))

            # Optional: Apply the mask to extract the colored region
            result = cv2.bitwise_and(cv_image, cv_image, mask=mask)

            # Just save references; do NOT call cv2.imshow here
            self.latest_frame = cv_image
            self.latest_result = result

            self.get_logger().info(
                f"CenterPixelColor: R:{avg_color[2]}, G:{avg_color[1]}, B:{avg_color[0]}, lower: {lower}, upper: {upper}"
            )
        except CvBridgeError as e:
            self.get_logger().error(f"Error converting image: {e}")
            return

    def gui_loop(self):
        if self.latest_frame is not None and self.latest_result is not None:
            # Optional: draw a small white dot at the center pixel being sampled
            display_frame = self.latest_frame.copy()
            h, w, _ = display_frame.shape
            cv2.circle(display_frame, (w // 2, h // 2), 5, (255, 255, 255), 1)

            cv2.imshow("Camera Feed", display_frame)
            cv2.imshow("Mask Result", self.latest_result)
            cv2.waitKey(1)

    def get_hsv_limits(self, bgr_color, h_tol=10, s_tol=60, v_tol=70):
        # 1. Convert single BGR color to a 1x1 pixel array and transform to HSV
        bgr_pixel = np.array([[bgr_color]], dtype=np.uint8)
        hsv_pixel = cv2.cvtColor(bgr_pixel, cv2.COLOR_BGR2HSV)[0][0]

        h, s, v = int(hsv_pixel[0]), int(hsv_pixel[1]), int(hsv_pixel[2])

        # 2. Calculate lower and upper bounds, clamping to valid OpenCV ranges
        # OpenCV Hue is 0-179; Saturation and Value are 0-255

        # Keep min S around 20-50 to avoid washing out into white/gray
        min_s, max_s = max(50, s - s_tol), min(255, s + s_tol)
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
