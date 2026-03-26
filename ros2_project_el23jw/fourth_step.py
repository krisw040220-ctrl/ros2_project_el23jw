# Exercise 4 - following a colour (green) and stopping upon sight of another (blue).

#from __future__ import division
# Step 4 - Detect all three RGB colours, follow the blue box and stop within 1 metre of it.
 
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
 
 
class Robot(Node):
    def __init__(self):
        super().__init__('robot')
 
        # Initialise a publisher to publish messages to the robot base
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.rate = self.create_rate(10)  # 10 Hz
 
        # Initialise any flags that signal a colour has been detected (default to false)
        self.green_found = False
        self.blue_found  = False
        self.red_found   = False
        self.too_close   = False
 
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
 
        cv2.namedWindow('camera_Feed', cv2.WINDOW_NORMAL)
        cv2.imshow('camera_Feed', image)
        cv2.resizeWindow('camera_Feed', 320, 240)
        cv2.waitKey(3)
 
        # Set the upper and lower bounds for the three colours you wish to identify
        hsv_green_lower = np.array([60 - self.sensitivity, 100, 100])
        hsv_green_upper = np.array([60 + self.sensitivity, 255, 255])
 
        hsv_blue_lower  = np.array([120 - self.sensitivity, 100, 100])
        hsv_blue_upper  = np.array([120 + self.sensitivity, 255, 255])
 
        hsv_red_lower   = np.array([0, 100, 100])
        hsv_red_upper   = np.array([0 + self.sensitivity, 255, 255])
        hsv_red_lower2  = np.array([179 - self.sensitivity, 100, 100])
        hsv_red_upper2  = np.array([179, 255, 255])
 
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
            c = max(contours, key=cv2.contourArea)
            if cv2.contourArea(c) > 100:
                (x, y), radius = cv2.minEnclosingCircle(c)
                cv2.circle(image, (int(x), int(y)), int(radius), (0, 255, 0), 2)
                self.green_found = True
 
        if self.green_found:
            print("Green detected")
 
        # --- Red contour detection ---
        contours, hierarchy = cv2.findContours(red_mask, mode=cv2.RETR_LIST, method=cv2.CHAIN_APPROX_SIMPLE)
        self.red_found = False
        if len(contours) > 0:
            c = max(contours, key=cv2.contourArea)
            if cv2.contourArea(c) > 100:
                (x, y), radius = cv2.minEnclosingCircle(c)
                cv2.circle(image, (int(x), int(y)), int(radius), (0, 0, 255), 2)
                self.red_found = True
 
        if self.red_found:
            print("Red detected")
 
        # --- Blue contour detection --- (main target)
        contours, hierarchy = cv2.findContours(blue_mask, mode=cv2.RETR_LIST, method=cv2.CHAIN_APPROX_SIMPLE)
        self.blue_found = False
        self.too_close  = False
        if len(contours) > 0:
            c = max(contours, key=cv2.contourArea)
            print(cv2.contourArea(c))
            if cv2.contourArea(c) > 100:
                (x, y), radius = cv2.minEnclosingCircle(c)
                cv2.circle(image, (int(x), int(y)), int(radius), (255, 0, 0), 2)
                self.blue_found = True
 
                # Check if the robot is too close to the blue box (within 1 metre)
                # The box appears large in the camera when the robot is close enough
                # 30000 pixels is approximately 1 metre away based on the box size
                if cv2.contourArea(c) > 30000:
                    self.too_close = True
                else:
                    self.too_close = False
 
        if self.blue_found:
            print("Blue detected")
 
        # Show the resultant images you have created
        cv2.namedWindow('threshold_Feed', cv2.WINDOW_NORMAL)
        cv2.imshow('threshold_Feed', image)
        cv2.resizeWindow('threshold_Feed', 320, 240)
        cv2.waitKey(3)
 
    def walk_forward(self):
        # Use what you learnt in lab 3 to make the robot move forwards
        desired_velocity = Twist()
        desired_velocity.linear.x = 0.2  # Forward with 0.2 m/s
 
        for _ in range(30):
            self.publisher.publish(desired_velocity)
            self.rate.sleep()
 
    def walk_backward(self):
        # Use what you learnt in lab 3 to make the robot move backwards
        desired_velocity = Twist()
        desired_velocity.linear.x = -0.2  # Backward with 0.2 m/s
 
        for _ in range(30):
            self.publisher.publish(desired_velocity)
            self.rate.sleep()
 
    def stop(self):
        # Use what you learnt in lab 3 to make the robot stop
        desired_velocity = Twist()
        desired_velocity.linear.x = 0.0
 
        self.publisher.publish(desired_velocity)
 
 
def main():
    def signal_handler(sig, frame):
        robot.stop()
        rclpy.shutdown()
 
    rclpy.init(args=None)
    robot = Robot()
 
    signal.signal(signal.SIGINT, signal_handler)
    thread = threading.Thread(target=rclpy.spin, args=(robot,), daemon=True)
    thread.start()
 
    try:
        while rclpy.ok():
            # Publish moves
            if robot.blue_found:
                if robot.too_close:
                    # Too close to blue box, stop
                    robot.stop()
                else:
                    # Blue box detected but not close enough, move forward
                    robot.walk_forward()
            else:
                robot.stop()
 
    except ROSInterruptException:
        pass
 
    # Remember to destroy all image windows before closing node
    cv2.destroyAllWindows()
 
 
if __name__ == '__main__':
    main()