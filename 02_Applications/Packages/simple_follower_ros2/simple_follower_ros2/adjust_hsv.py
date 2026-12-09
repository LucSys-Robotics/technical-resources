#!/usr/bin/env python3

import cv2
import cv_bridge

import numpy as np
import rclpy
import time
import numpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from rclpy.qos import QoSProfile
from geometry_msgs.msg import Twist

def nothing(s):
    pass


class Adjust_hsv(Node):
    def __init__(self):
        super().__init__('Adjust_hsv')
        self.bridge = cv_bridge.CvBridge()
        qos = QoSProfile(depth=10)
        self.mat = None


        self.image_sub = self.create_subscription(Image,'/camera/color/image_raw',self.image_callback,qos)
        self.tmp=0


    def image_callback(self, msg):
        if self.tmp==0:
            cv2.namedWindow('Adjust_hsv',cv2.WINDOW_NORMAL)
            cv2.createTrackbar("lowerbH",'Adjust_hsv',0,255,nothing)
            cv2.createTrackbar("lowerbS",'Adjust_hsv',0,255,nothing)
            cv2.createTrackbar("lowerbV",'Adjust_hsv',0,255,nothing)
            cv2.createTrackbar("upperbH",'Adjust_hsv',0,255,nothing)
            cv2.createTrackbar("upperbS",'Adjust_hsv',0,255,nothing)
            cv2.createTrackbar("upperbV",'Adjust_hsv',0,255,nothing)
            self.tmp=1
        lowerbH=cv2.getTrackbarPos("lowerbH",'Adjust_hsv')
        lowerbS=cv2.getTrackbarPos("lowerbS",'Adjust_hsv')
        lowerbV=cv2.getTrackbarPos("lowerbV",'Adjust_hsv')
        upperbH=cv2.getTrackbarPos("upperbH",'Adjust_hsv')
        upperbS=cv2.getTrackbarPos("upperbS",'Adjust_hsv')
        upperbV=cv2.getTrackbarPos("upperbV",'Adjust_hsv')

        image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        # HSV separates an RGB image into hue H, saturation S and value V.
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        # Color bounds: values below the lower bound become zero in the mask.
        # The upper bound masks image values above that bound to zero.
        # Values between lower and upper become 255.
        kernel = numpy.ones((5,5),numpy.uint8)
        hsv_erode = cv2.erode(hsv,kernel,iterations=1)
        hsv_dilate = cv2.dilate(hsv_erode,kernel,iterations=1)


        mask=cv2.inRange(hsv_dilate,(lowerbH,lowerbS,lowerbV),(upperbH,upperbS,upperbV))
        masked = cv2.bitwise_and(image, image, mask=mask)
        # Consider only a 20-row image band; use NumPy slicing to clear the surrounding region before drawing the indicator.
        #cv2.imshow("img", image)
        cv2.imshow("Adjust_hsv", masked)
        cv2.waitKey(3)


def main(args=None):
    rclpy.init(args=args)
    print('start patrolling')
    adjust_hsv = Adjust_hsv()
    while rclpy.ok():
        rclpy.spin_once(adjust_hsv)
        time.sleep(0.1)

    adjust_hsv.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
