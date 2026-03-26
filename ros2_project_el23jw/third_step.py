# Exercise 3 - If green object is detected, and above a certain size, then send a message (print or use lab2)

# Step 3 - If green/blue/red object is detected, and above a certain size, draw a circle around it.
 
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
 
        # Initialise any flags that signal a colour has been detected (default to false)
        self.green_found = False
        self.blue_found  = False
        self.red_found   = False
 
        # Initialise the value you wish to use for sensitivity in the colour detection (10 should be enough)
        self.sensitivity = 10
 
        # Initialise a CvBridge() and set up a subscriber to the image topic you wish to use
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
 
        # Set the upper and lower bounds for the colours you wish to identify
        hsv_green_lower = np.array([60 - self.sensitivity, 100, 100])
        hsv_green_upper = np.array([60 + self.sensitivity, 255, 255])
 
        hsv_blue_lower = np.array([120 - self.sensitivity, 100, 100])
        hsv_blue_upper = np.array([120 + self.sensitivity, 255, 255])
 
        hsv_red_lower  = np.array([0, 100, 100])
        hsv_red_upper  = np.array([0 + self.sensitivity, 255, 255])
        hsv_red_lower2 = np.array([179 - self.sensitivity, 100, 100])
        hsv_red_upper2 = np.array([179, 255, 255])
 
        # Convert the rgb image into a hsv image
        Hsv_image = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
 
        # Filter out everything but a particular colour using the cv2.inRange() method
        green_mask = cv2.inRange(Hsv_image, hsv_green_lower, hsv_green_upper)
        blue_mask  = cv2.inRange(Hsv_image, hsv_blue_lower,  hsv_blue_upper)
        red_mask1  = cv2.inRange(Hsv_image, hsv_red_lower,   hsv_red_upper)
        red_mask2  = cv2.inRange(Hsv_image, hsv_red_lower2,  hsv_red_upper2)
        red_mask   = cv2.bitwise_or(red_mask1, red_mask2)
 
        # Apply the mask to the original image using the cv2.bitwise_and() method
        mask_image  = cv2.bitwise_or(green_mask, blue_mask)
        mask_image  = cv2.bitwise_or(mask_image, red_mask)
        final_image = cv2.bitwise_and(image, image, mask=mask_image)
 
        # --- Green contour detection ---
        contours, hierarchy = cv2.findContours(green_mask, mode=cv2.RETR_LIST, method=cv2.CHAIN_APPROX_SIMPLE)
        self.green_found = False
        if len(contours) > 0:
            # Use the max() method to find the largest contour
            c = max(contours, key=cv2.contourArea)
 
            # Check if the area of the shape is big enough to be considered
            if cv2.contourArea(c) > 100:
                # minEnclosingCircle can find the centre and radius of the largest contour
                (x, y), radius = cv2.minEnclosingCircle(c)
                center = (int(x), int(y))
                radius = int(radius)
                # Draw a circle on the contour
                cv2.circle(image, center, radius, (0, 255, 0), 2)
                # Alter the value of the flag
                self.green_found = True
 
        # If the flag is true, print that the colour has been detected
        if self.green_found:
            print("Green detected")
 
        # --- Blue contour detection ---
        contours, hierarchy = cv2.findContours(blue_mask, mode=cv2.RETR_LIST, method=cv2.CHAIN_APPROX_SIMPLE)
        self.blue_found = False
        if len(contours) > 0:
            c = max(contours, key=cv2.contourArea)
            if cv2.contourArea(c) > 100:
                (x, y), radius = cv2.minEnclosingCircle(c)
                center = (int(x), int(y))
                radius = int(radius)
                cv2.circle(image, center, radius, (255, 0, 0), 2)
                self.blue_found = True
 
        if self.blue_found:
            print("Blue detected")
 
        # --- Red contour detection ---
        contours, hierarchy = cv2.findContours(red_mask, mode=cv2.RETR_LIST, method=cv2.CHAIN_APPROX_SIMPLE)
        self.red_found = False
        if len(contours) > 0:
            c = max(contours, key=cv2.contourArea)
            if cv2.contourArea(c) > 100:
                (x, y), radius = cv2.minEnclosingCircle(c)
                center = (int(x), int(y))
                radius = int(radius)
                cv2.circle(image, center, radius, (0, 0, 255), 2)
                self.red_found = True
 
        if self.red_found:
            print("Red detected")
 
        # Show the resultant images you have created
        cv2.namedWindow('threshold_Feed', cv2.WINDOW_NORMAL)
        cv2.imshow('threshold_Feed', image)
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
