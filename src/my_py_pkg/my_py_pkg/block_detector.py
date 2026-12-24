import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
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
            center_pixel_color = cv_image[y, x]

            # Get the HSV limits for the center pixel color
            lower, upper = self.get_hsv_limits(center_pixel_color)

            # Create the binary mask (255 = in range, 0 = out of range)
            mask = cv2.inRange(hsv, lower, upper)

            # Optional: Apply the mask to extract the colored region
            result = cv2.bitwise_and(cv_image, cv_image, mask=mask)

            # Just save references; do NOT call cv2.imshow here
            self.latest_frame = cv_image
            self.latest_result = result

            self.get_logger().info(
                f"CenterPixelColor: R:{center_pixel_color[2]}, G:{center_pixel_color[1]}, B:{center_pixel_color[0]}, lower: {lower}, upper: {upper}"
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

    def get_hsv_limits(self, bgr_color, h_tol=10, s_tol=50, v_tol=50):
        # 1. Convert single BGR color to a 1x1 pixel array and transform to HSV
        bgr_pixel = np.array([[bgr_color]], dtype=np.uint8)
        hsv_pixel = cv2.cvtColor(bgr_pixel, cv2.COLOR_BGR2HSV)[0][0]

        h, s, v = int(hsv_pixel[0]), int(hsv_pixel[1]), int(hsv_pixel[2])

        # 2. Calculate lower and upper bounds, clamping to valid OpenCV ranges
        # OpenCV Hue is 0-179; Saturation and Value are 0-255
        lower = np.array(
            [
                max(0, h - h_tol),
                max(
                    20, s - s_tol
                ),  # Keep min S around 20-50 to avoid washing out into white/gray
                max(
                    20, v - v_tol
                ),  # Keep min V around 20-50 to avoid matching pure black shadows
            ],
            dtype=np.uint8,
        )

        upper = np.array(
            [min(179, h + h_tol), min(255, s + s_tol), min(255, v + v_tol)],
            dtype=np.uint8,
        )

        return lower, upper


def main(args=None):
    rclpy.init(args=args)
    node = BlockDetector()

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        cv2.destroyAllWindows()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()


# //- Create a subscriber to /camera/color/image_raw.
# //*- Implement a callback that receives an Image message.
# // - Print the image width, height and encoding from that message.
# Here are the keywords I suggest researching independently:
# - ROS2 cv_bridge
# - imgmsg_to_cv2
# - OpenCV imshow
# - OpenCV waitKey
# - ROS2 sensor data QoS

# For now, I only want you to accomplish three things:
# 1. Subscribe to /camera/color/image_raw.
# 2. Receive the sensor_msgs/msg/Image message.
# 3. Convert and display the image using OpenCV.


# Node	Input	Output
# Block Detector	Camera image	Block width in pixels, center position, detection status
# Distance Estimator	Block detection, camera calibration	Estimated physical distance
# Movement Controller	Desired distance, measured distance	Robot velocity commands and completion status
# Arm Controller	Requested arm operation	Servo commands and operation status
# Task Coordinator	Status of other nodes	Instructions to movement and arm controllers
