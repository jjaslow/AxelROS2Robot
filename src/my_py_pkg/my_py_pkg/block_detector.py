import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
import cv2
from cv_bridge import CvBridge, CvBridgeError
import numpy as np

class BlockDetector(Node):

    def __init__(self):
        super().__init__('block_detector')

        self.bridge = CvBridge()

        self.subscription = self.create_subscription(Image, '/camera/color/image_raw', self._image_callback, qos_profile_sensor_data)
                #interface show sensor_msgs/msg/Image

    def _image_callback(self, msg):
        # Print the image width, height and encoding from the message
        #self.get_logger().info(f'Image received: width={msg.width}, height={msg.height}, encoding={msg.encoding}, frameId={msg.header.frame_id}')
        try:
            # Convert the ROS Image message to a CV2 image
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

            # Display the image using OpenCV
            cv2.imshow('Camera Feed', cv_image)
            cv2.waitKey(1)  # Add a small delay to allow the image to be displayed

            y = msg.height // 2
            x = msg.width // 2
            center_pixel_color = cv_image[y, x] 

            hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)
            lower, upper = get_hsv_limits(center_pixel_color)

            # 4. Create the binary mask (255 = in range, 0 = out of range)
            mask = cv2.inRange(hsv, lower, upper)

            # 5. Optional: Apply the mask to extract the colored region
            result = cv2.bitwise_and(cv_image, cv_image, mask=mask)

            cv2.imshow('Camera Feed2', result)
            cv2.waitKey(1)  # Add a small delay to allow the image to be displayed

            self.get_logger().info(f'CenterPixelColor: R:{center_pixel_color[2]}, G:{center_pixel_color[1]}, B:{center_pixel_color[0]}, lower: {lower}, upper: {upper}')
        except CvBridgeError as e:
            self.get_logger().error(f'Error converting image: {e}')
            return
        

def get_hsv_limits(bgr_color, h_tol=10, s_tol=50, v_tol=50):
    # 1. Convert single BGR color to a 1x1 pixel array and transform to HSV
    bgr_pixel = np.uint8([[bgr_color]])
    hsv_pixel = cv2.cvtColor(bgr_pixel, cv2.COLOR_BGR2HSV)[0][0]
    
    h, s, v = int(hsv_pixel[0]), int(hsv_pixel[1]), int(hsv_pixel[2])

    # 2. Calculate lower and upper bounds, clamping to valid OpenCV ranges
    # OpenCV Hue is 0-179; Saturation and Value are 0-255
    lower = np.array([
        max(0, h - h_tol),
        max(20, s - s_tol),  # Keep min S around 20-50 to avoid washing out into white/gray
        max(20, v - v_tol)   # Keep min V around 20-50 to avoid matching pure black shadows
    ], dtype=np.uint8)

    upper = np.array([
        min(179, h + h_tol),
        min(255, s + s_tol),
        min(255, v + v_tol)
    ], dtype=np.uint8)

    return lower, upper


def main(args=None):
    rclpy.init(args=args)
    node = BlockDetector()

    try:
        rclpy.spin(node)
    except(KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        cv2.destroyAllWindows()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()


#//- Create a subscriber to /camera/color/image_raw.
#//*- Implement a callback that receives an Image message.
#// - Print the image width, height and encoding from that message.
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