#!/usr/bin/env python3

## @file move_robot.py
#  @brief A ROS node for PID-based line following using OpenCV.
#  @details This script subscribes to a camera feed, masks for specific HSV colors,
#           calculates the centroid of the path, and publishes Twist commands.
#  @author Taiga Momose
#  @date 2026-01-28

import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError
import cv2
import numpy as np

## @var pub
#  @brief Publishes to cmd_vel and gives it a queue stack of size 10
pub = rospy.Publisher('cmd_vel', Twist , queue_size=10) 

## @var lower_bound, upper_bound colour filter
#  @brief Lower HSV boundary for line detection [H, S, V].
lower_bound = np.array([99, 60, 60])
upper_bound = np.array([120, 255, 255])

## @var kP, kD
#  @brief Proportional and derivative gain for the PID controller.
kP = 0.008 
kD = 0.001

## @var base_speed
#  @brief forward speed of the robot!
base_speed = 1.0

## @var last_error
#  @brief Stores the error from the previous frame for derivative calculation.
last_error = 0.0

## @brief Initializes the ROS node and subscribers.
#  @details Sets up the 'linefollow' node, subscribes to the camera topic, and enters 
# a blocking spin loop.
def linefollow():
    rospy.init_node('linefollow', anonymous=True) # setting up node
    rospy.Subscriber('/rrbot/camera1/image_raw', Image, linelogic) 
    rospy.spin()
    
## @brief Main control logic for the robot
#  @param feed The image message from the camera
#  @note the 'global last error' apparently required for last error to be updated
def linelogic(feed):
    global last_error
    x_centroid = 0.0
    cv_image = CvBridge().imgmsg_to_cv2(feed, "bgr8")

    height, width, channels = cv_image.shape

    ## @var x_center
    #  @brief find center
    x_center = width/2

    ## @brief crop image to just bottom quarter
    cv_image =  cv_image[int(3*height/4):int(height), 0:int(width)]

    ## @brief Convert to HSV
    cv_image = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)

    ## @brief Removes holes in binary threshold output without introducing gradient
    cv_image = cv2.GaussianBlur(cv_image, (5,5), 15)
    
    ## @brief Threshold masking to make only the path white
    mask = cv2.inRange(cv_image, lower_bound, upper_bound)

    ## @brief Find centroid of the white path; prevents division by zero
    Moment = cv2.moments(mask, binaryImage = True)
    if (Moment['m00'] != 0):
        x_centroid = float(Moment['m10']/Moment['m00'])

    ## @var error
    #  @brief error between center of the screen and path centroid
    error = x_center - x_centroid

    ## @var Prop
    #  @brief P term
    Prop = kP * error

    ## @var Deriv
    #  @brief D term
    Deriv = kD * (error - last_error)

    ## @var angle
    #  @brief correction steering
    angle = float(Prop + Deriv)

    ## @var move
    #  @brief variable to publish
    move = Twist()
    move.linear.x = base_speed
    move.angular.z = angle
    
    last_error = error

    rospy.loginfo_throttle(1.0, f"cx={x_centroid}, error{last_error}, angular={angle}")
    cv2.imshow("feed", mask)
    cv2.waitKey(1)

    ## @brief steer the bot!
    pub.publish(move)
    
## @brief actual loop
if __name__ == '__main__':
    try:
        linefollow()
    except rospy.ROSInterruptException:
        pass