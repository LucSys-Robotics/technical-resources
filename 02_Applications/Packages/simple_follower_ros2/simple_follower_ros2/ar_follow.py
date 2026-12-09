#!/usr/bin/env python3
# coding=utf-8

import rclpy
from geometry_msgs.msg import Twist,Vector3
from std_msgs.msg import String
from math import copysign
from rclpy.node import Node
from rclpy.qos import QoSProfile
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker

#from dynamic_reconfigure.server import Server
#from simple_follower.cfg import arPIDConfig


class ArFollower(Node):
        def __init__(self):

                super().__init__('arfollower')

                # Initialize parameters.
                self.linearfront_p = 0.3
                self.linearback_p = 0.6
                self.angularleft_p = 0.5
                self.angularright_p =0.5
                self.d_param = 0.8

                self.max_angular_speed =0.5
                self.min_angular_speed =-0.5
                self.max_linear_speed =0.2
                self.min_linear_speed =-0.2
                self.goal_x =0.6
                self.goal_y =0.0

                # Subscribe to AR-marker poses and publish velocity.
                qos = QoSProfile(depth=10)
                self.cmdvelpublisher=self.create_publisher(Twist,'/cmd_vel',qos)
                self.arposesubscriber=self.create_subscription(
                        Marker,
                        '/aruco_single/marker',
                        self.set_cmd_vel,
                        qos)

                self.move_cmd = Twist()
                self.move_cmd.linear.x = 0.0
                self.move_cmd.angular.z = 0.0


        def set_cmd_vel(self, msg):

                offset_y = 0.15 # Offset between the robot center and the detected marker center.
                target_offset_y = msg.pose.position.x - offset_y # Corrected marker X corresponds to ROS Y.
                target_offset_x = msg.pose.position.z # Marker Z corresponds to ROS X.

                # When robot-to-marker distance differs from the target distance.
                if target_offset_x > self.goal_x:
                        linearspeed = target_offset_x * self.linearfront_p
                        if linearspeed < 0.01:
                                linearspeed = 0.0
                                # Zero very small speeds to avoid oscillation.
                        if linearspeed > self.max_linear_speed:
                                linearspeed = self.max_linear_speed
                                # Limit velocity.
                        self.move_cmd.linear.x = linearspeed
                        # When the marker center differs from the robot center.
                        if target_offset_y > self.goal_y:
                                angularspeed = target_offset_y * self.angularleft_p
                                if angularspeed < 0.01:
                                        angularspeed = 0.0
                                        # Zero very small speeds to avoid oscillation.
                                if angularspeed > self.max_angular_speed:
                                        angularspeed = self.max_angular_speed
                                        # Limit velocity.
                                self.move_cmd.angular.z = -angularspeed
                        else:
                                angularspeed = target_offset_y * self.angularright_p
                                if abs(angularspeed) < 0.01:
                                        angularspeed = 0.0
                                if abs(angularspeed) > self.max_angular_speed:
                                        angularspeed = -self.max_angular_speed
                                self.move_cmd.angular.z = -angularspeed
                else:
                        linearspeed = (target_offset_x - self.goal_x) * self.linearback_p
                        if abs(linearspeed) < 0.01:
                                linearspeed = 0.0
                        if linearspeed > self.max_linear_speed:
                                linearspeed = -self.max_linear_speed
                        self.move_cmd.linear.x = linearspeed
                        # When the marker center differs from the robot center.
                        if target_offset_y > self.goal_y:
                                angularspeed = target_offset_y * self.angularleft_p
                                if angularspeed < 0.01:
                                        angularspeed = 0.0
                                        # Zero very small speeds to avoid oscillation.
                                if angularspeed > self.max_angular_speed:
                                        angularspeed = self.max_angular_speed
                                        # Limit velocity.
                                self.move_cmd.angular.z = -angularspeed
                        else:
                                angularspeed = target_offset_y * self.angularright_p
                                if abs(angularspeed) < 0.01:
                                        angularspeed = 0.0
                                if abs(angularspeed) > self.max_angular_speed:
                                        angularspeed = -self.max_angular_speed
                                self.move_cmd.angular.z = -angularspeed

                self.cmdvelpublisher.publish(self.move_cmd)


def main(args=None):

        rclpy.init(args=args)
        print('ar following start!')
        arfollower=ArFollower()
        try:
                rclpy.spin(arfollower)
        except:
                ArFollower.destroy_node()
                rclpy.shutdown()


if __name__ == '__main__':
    main()
