# Exercise 2 - detecting two colours, and filtering out the third colour and background.



# Step 2 - Detecting three colours (red, green, blue), and filtering out the background.
 
import threading
import sys, time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Vector3
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError
from rclpy.exceptions import ROSInterruptException
import signal
 
 
class colourIdentifier(Node):
    def __init__(self):
        super().__init__('cI')
 
        # Initialise the value you wish to use for sensitivity in the colour detection (10 should be enough)
        self.sensitivity = 10
 
        # Initialise a CvBridge() and set up a subscriber to the image topic
        self.bridge = CvBridge()
        self.subscription = self.create_subscription(Image, '/camera/image_raw', self.callback, 10)
        self.subscription  # prevent unused variable warning
 
    def callback(self, data):
 
        # Convert the received image into a opencv image
        # But remember that you should always wrap a call to this conversion method in an exception handler
        try:
            image = self.bridge.imgmsg_to_cv2(data, 'bgr8')
        except CvBridgeError as e:
            self.get_logger().error(f'CvBridge Error: {e}')
            return
 
        # Show the original camera feed
        cv2.namedWindow('camera_Feed', cv2.WINDOW_NORMAL)
        cv2.imshow('camera_Feed', image)
        cv2.resizeWindow('camera_Feed', 320, 240)
        cv2.waitKey(3)
 
        # Set the upper and lower bounds for the three colours you wish to identify
        # Green: hue ~ 60
        hsv_green_lower = np.array([60 - self.sensitivity, 100, 100])
        hsv_green_upper = np.array([60 + self.sensitivity, 255, 255])
 
        # Blue: hue ~ 120
        hsv_blue_lower = np.array([120 - self.sensitivity, 100, 100])
        hsv_blue_upper = np.array([120 + self.sensitivity, 255, 255])
 
        # Red: hue wraps around in HSV (near 0 and near 179)
        hsv_red_lower  = np.array([0, 100, 100])
        hsv_red_upper  = np.array([0 + self.sensitivity, 255, 255])
        hsv_red_lower2 = np.array([179 - self.sensitivity, 100, 100])
        hsv_red_upper2 = np.array([179, 255, 255])
 
        # Convert the rgb image into a hsv image
        Hsv_image = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
 
        # Filter out everything but particular colours using the cv2.inRange() method
        # Do this for each colour
        green_mask = cv2.inRange(Hsv_image, hsv_green_lower, hsv_green_upper)
        blue_mask  = cv2.inRange(Hsv_image, hsv_blue_lower,  hsv_blue_upper)
        red_mask1  = cv2.inRange(Hsv_image, hsv_red_lower,   hsv_red_upper)
        red_mask2  = cv2.inRange(Hsv_image, hsv_red_lower2,  hsv_red_upper2)
 
        # Combine the red masks (red wraps around in HSV so needs two masks)
        red_mask = cv2.bitwise_or(red_mask1, red_mask2)
 
        # To combine the masks you should use the cv2.bitwise_or() method
        # You can only bitwise_or two images at once, so multiple calls are necessary for more than two colours
        mask_image = cv2.bitwise_or(green_mask, blue_mask)
        mask_image = cv2.bitwise_or(mask_image, red_mask)
 
        # Apply the mask to the original image using the cv2.bitwise_and() method
        # Bitwise and an image with itself and pass the mask to the mask parameter
        final_image = cv2.bitwise_and(image, image, mask=mask_image)
 
        # Show the resultant images you have created
        cv2.namedWindow('threshold_Feed', cv2.WINDOW_NORMAL)
        cv2.imshow('threshold_Feed', final_image)
        cv2.resizeWindow('threshold_Feed', 320, 240)
        cv2.waitKey(3)
 
 
def main():
    def signal_handler(sig, frame):
        rclpy.shutdown()
 
    rclpy.init(args=None)
    cI = colourIdentifier()
 
    signal.signal(signal.SIGINT, signal_handler)
    thread = threading.Thread(target=rclpy.spin, args=(cI,), daemon=True)
    thread.start()
 
    try:
        while rclpy.ok():
            continue
    except ROSInterruptException:
        pass
 
    # Remember to destroy all image windows before closing node
    cv2.destroyAllWindows()
 
 
if __name__ == '__main__':
    main()
