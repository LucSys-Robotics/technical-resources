/* Function: obstacle avoidance. */
#include "rclcpp/rclcpp.hpp"
#include <signal.h>
#include <geometry_msgs/msg/twist.hpp>
#include <string.h>
#include <math.h>
#include <iostream>
#include <turn_on_wheeltec_robot/msg/position.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/int8.hpp>
#include <std_msgs/msg/string.hpp>


using namespace std;

geometry_msgs::msg::Twist cmd_vel_msg;    // Velocity-command data.
geometry_msgs::msg::Twist cmd_vel_avoid;    // Velocity-command data.
geometry_msgs::msg::Twist cmd_vel_data;    // Velocity-command data.

float distance1=100.0;    // Obstacle distance.
float dis_angleX=0.0;    // Obstacle bearing: forward is zero degrees, right is positive and left is negative.
double safe_distence;
double danger_distence;
double danger_angular;
double avoidance_kv;
double avoidance_kw;
double max_vel_x;
double min_vel_x;
double max_vel_theta;
double min_vel_theta;

/* Subscription callback; input from laserTracker.py; no return value. */
void current_position_Callback(const turn_on_wheeltec_robot::msg::Position& msg)
{
        distance1 = msg.distance;
        dis_angleX = msg.angle_x;
}

/* Raw chassis-motion subscription callback; input cmd_msg from command_recognition.cpp; no return value. */
void cmd_vel_ori_Callback(const geometry_msgs::msg::Twist& msg)
{
        cmd_vel_msg.linear.x = msg.linear.x;
        cmd_vel_msg.angular.z = msg.angular.z;

        cmd_vel_data.linear.x = msg.linear.x;
        cmd_vel_data.angular.z = msg.angular.z;
}


/* Main function; no arguments/return value. Original terminal example sources Humble and the user's workspace before launching wheeltec_multi wheeltec_slave.launch.py; use the actual workspace path. */
int main(int argc, char** argv)
{
        int temp_count = 0;    // Counter variable.
        rclcpp::init(argc,argv);    // Initialize the ROS node.
        rclcpp::Node::SharedPtr nh = std::make_shared<rclcpp::Node>("multi_avoidance");
        auto cmd_vel_Pub = nh->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
        auto cmdori_sub = nh->create_subscription<geometry_msgs::msg::Twist>("cmd_vel_ori", 5,cmd_vel_ori_Callback);
        auto current_position_sub = nh->create_subscription<turn_on_wheeltec_robot::msg::Position>("object_tracker/current_position", 5,current_position_Callback);

        nh->declare_parameter<double>("safe_distence",0.5);
        nh->get_parameter("safe_distence", safe_distence);
        nh->declare_parameter<double>("danger_distence",0.2);
        nh->get_parameter("danger_distence", danger_distence);
        nh->declare_parameter<double>("danger_angular",0.785);
        nh->get_parameter("danger_angular", danger_angular);
        nh->declare_parameter<double>("avoidance_kv",0.2);
        nh->get_parameter("avoidance_kv", avoidance_kv);
        nh->declare_parameter<double>("avoidance_kw",0.3);
        nh->get_parameter("avoidance_kw", avoidance_kw);
        nh->declare_parameter<double>("max_vel_x",1.5);
        nh->get_parameter("max_vel_x", max_vel_x);
        nh->declare_parameter<double>("min_vel_x",0.05);
        nh->get_parameter("min_vel_x", min_vel_x);
        nh->declare_parameter<double>("max_vel_theta",1.5);
        nh->get_parameter("max_vel_theta", max_vel_theta);
        nh->declare_parameter<double>("min_vel_theta",0.05);
        nh->get_parameter("min_vel_theta", min_vel_theta);

        rclcpp::Rate loop_rate(10);
        while(rclcpp::ok())
        {
                avoidance_kw = fabs(avoidance_kw);
                if(distance1<safe_distence && distance1>danger_distence)		// Between the configured safe/danger distances, adjust speed and heading to avoid obstacles.
                {
                        //printf("distance1= %f\n",distance1);
                        cmd_vel_msg.linear.x = cmd_vel_data.linear.x - fabs(cmd_vel_data.linear.x)*avoidance_kv*cos(dis_angleX)/distance1;// Subtract a reverse-velocity component from the original velocity.
                        if(fabs(cmd_vel_msg.linear.x)>fabs(cmd_vel_data.linear.x) && cmd_vel_msg.linear.x*cmd_vel_data.linear.x>0)cmd_vel_msg.linear.x=cmd_vel_data.linear.x;// Prevent acceleration.
                        if(dis_angleX<0)avoidance_kw=-avoidance_kw;											// Obstacles on opposite sides require opposite heading corrections.
                        cmd_vel_msg.angular.z = cmd_vel_data.angular.z + avoidance_kw*cos(dis_angleX)/distance1;

                }
                else if(distance1<danger_distence)				// Inside the danger distance, prioritize moving away from the obstacle.
                {
                        //printf("distance1= %f\n",distance1);
                        cmd_vel_msg.linear.x =  - avoidance_kv*cos(dis_angleX);
                        if(dis_angleX<0)avoidance_kw=-avoidance_kw;
                        cmd_vel_msg.angular.z = avoidance_kw*cos(dis_angleX);
                }
                else										// Otherwise output the original velocity.
                {
                        cmd_vel_msg.linear.x = cmd_vel_data.linear.x;
                        cmd_vel_msg.angular.z = cmd_vel_data.angular.z;
                }

                // Velocity limits.
                if(cmd_vel_msg.linear.x > max_vel_x)
                        cmd_vel_msg.linear.x=max_vel_x;
                else if(cmd_vel_msg.linear.x < -max_vel_x)
                        cmd_vel_msg.linear.x=-max_vel_x;
                if(fabs(cmd_vel_msg.linear.x) < min_vel_x)
                        cmd_vel_msg.linear.x=0;
                if(cmd_vel_msg.angular.z > max_vel_theta)
                        cmd_vel_msg.angular.z=max_vel_theta;
                else if(cmd_vel_msg.angular.z < -max_vel_theta)
                        cmd_vel_msg.angular.z=-max_vel_theta;
                if(fabs(cmd_vel_msg.angular.z) < min_vel_theta)
                        cmd_vel_msg.angular.z=0;

                cmd_vel_Pub->publish(cmd_vel_msg);
                rclcpp::spin_some(nh);
                loop_rate.sleep();
        }

        return 0;
}
