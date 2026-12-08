/* Author: lyk. Function: multi-robot formation. */
#include "rclcpp/rclcpp.hpp"
#include <stdexcept>
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"
#include "tf2/LinearMath/Transform.h"
#include "tf2/utils.h"
#include "tf2_ros/buffer.h"
#include <tf2/convert.h>
#include <geometry_msgs/msg/twist.hpp>
#include "geometry_msgs/msg/transform_stamped.hpp"
#include <nav_msgs/msg/odometry.hpp>
#include "sensor_msgs/msg/laser_scan.hpp"
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/bool.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <std_msgs/msg/float32_multi_array.hpp>


int multi_mode = 2;// Formation modes: 1 rotates the entire formation; 2 rotates each robot in place.

double e_linear_x = 0;    // Follower X error relative to the target, along the robot's forward/reverse direction.
double e_linear_y = 0;    // Follower Y error relative to the target, along the robot's lateral direction.
double e_angular_z = 0;    // Follower heading error relative to the target.
double angular_turn = 0;     // Correct follower movement direction.

double slave_x = 0.8;    // Target X coordinate.
double slave_y = -0.8;    // Target Y coordinate.

double max_vel_x=1.0;     // Maximum speed limit.
double min_vel_x=0.05;     // Minimum speed limit.
double max_vel_theta=1.0; // Maximum angular-speed limit.
double min_vel_theta=0.05;// Minimum angular-speed limit.
#include <tf2/convert.h>

double k_v=1;   // For longitudinal error correction, larger k_v gives higher linear speed.
double k_l=1;   // For lateral error correction, larger k_l gives higher angular speed.
double k_a=1;   // For heading-error correction, larger k_a gives higher angular speed.

bool avoidance;

// TF transform parameters.
std::string base_frame;
std::string base_to_slave;
std::string tf_prefix_;

// Leader velocity.
float odom_linear_x=0;
float odom_linear_y=0;
float odom_angular_z=0;

// Leader velocity.
float trans_x=0;
float trans_y=0;
float trans_z=0;

// Successful initial-pose flag.
bool setpose=0;

/* Leader-information subscription callback; input cmd_msg from command_recognition.cpp; no return value. */
void vel_Callback(const std_msgs::msg::Float32MultiArray::ConstPtr& msg)
{
  // Leader X/Y position and heading.
  trans_x = msg->data[0];
  trans_y = msg->data[1];
  trans_z = msg->data[2];
  // Leader linear and angular velocity.
  odom_linear_x = msg->data[3];
  odom_linear_y = msg->data[4];
  odom_angular_z = msg->data[5];
  if(fabs(odom_linear_x)<min_vel_x)odom_linear_x=0;
}
void multi_mode_Callback(const std_msgs::msg::Int32& msg)
{
  multi_mode = msg.data;
}

void setpose_Callback(const std_msgs::msg::Bool& msg)
{
  setpose = msg.data;
}


int main(int argc, char** argv){

  rclcpp::init(argc,argv);    // Initialize the ROS node.
  rclcpp::Node::SharedPtr nh = std::make_shared<rclcpp::Node>("multi_slave");
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_Pub;

  nh->declare_parameter<int>("multi_mode",2);
  nh->get_parameter("multi_mode", multi_mode);
  nh->declare_parameter<double>("slave_x",0.6);
  nh->get_parameter("slave_x", slave_x);
  nh->declare_parameter<double>("slave_y",-0.6);
  nh->get_parameter("slave_y", slave_y);
  nh->declare_parameter<double>("max_vel_x",1);
  nh->get_parameter("max_vel_x", max_vel_x);
  nh->declare_parameter<double>("min_vel_x",0.05);
  nh->get_parameter("min_vel_x", min_vel_x);
  nh->declare_parameter<double>("max_vel_theta",1);
  nh->get_parameter("max_vel_theta", max_vel_theta);
  nh->declare_parameter<double>("min_vel_theta",0.05);
  nh->get_parameter("min_vel_theta", min_vel_theta);
  nh->declare_parameter<double>("k_v",1);
  nh->get_parameter("k_v", k_v);
  nh->declare_parameter<double>("k_l",1);
  nh->get_parameter("k_l", k_l);
  nh->declare_parameter<double>("k_a",1);
  nh->get_parameter("k_a", k_a);
  nh->declare_parameter<bool>("avoidance",true);
  nh->get_parameter("avoidance", avoidance);

  cmd_vel_Pub = nh->create_publisher<geometry_msgs::msg::Twist>("cmd_vel_ori", 10);
  auto vel_sub = nh->create_subscription<std_msgs::msg::Float32MultiArray>("/multfodom", 5,vel_Callback);
  auto multi_mode_sub = nh->create_subscription<std_msgs::msg::Int32>("/multi_mode_topic", 5,multi_mode_Callback);
  auto setpose_sub = nh->create_subscription<std_msgs::msg::Bool>("/set_initialpose", 5,setpose_Callback);


// Intermediate variable.
  geometry_msgs::msg::Twist vel_msg;
  double e_angular_x = 0;
  double e_angular_y = 0;
  slave_x = slave_x+slave_y;
  slave_y = slave_x-slave_y;
  slave_x = -(slave_x-slave_y);// The source describes desired slave_x/slave_y coordinates relative to the leader, with right as positive X and forward as positive Y; inspect actual transforms rather than assuming a universal convention.

  // Intermediate TF variables.
  geometry_msgs::msg::TransformStamped transformSM1,transformSM2;
  tf2_ros::Buffer buffer1(nh->get_clock());
  tf2_ros::Buffer buffer2(nh->get_clock());
  tf2_ros::TransformListener tfListener1(buffer1);
  tf2_ros::TransformListener tfListener2(buffer2);
  rclcpp::Rate rate(10.0);

  // Wait for initial-pose completion.
  while (!setpose)
  {
    rclcpp::spin_some(nh);
  }
  rclcpp::Rate(1).sleep();

  while (rclcpp::ok()){

    // Choose the motion model according to formation mode.
    if(multi_mode==1)
    {
      // Read follower coordinates.

      try
      {
        transformSM1 = buffer1.lookupTransform("map", "base_link",tf2::TimePoint());
        transformSM2 = buffer2.lookupTransform("base_link","map", tf2::TimePoint());
      }
      catch (tf2::TransformException ex)
      {
        RCLCPP_INFO(nh->get_logger(), "transform lookup unsuccessful");
        rclcpp::Rate(1).sleep();
        continue;
      }

      // Compute _baselinktoslave, the transform from the follower to its desired position.
      tf2::Transform maptobaselink , baselinktoslave , maptoslave , _baselinktoslave;
      maptobaselink.setOrigin(tf2::Vector3(trans_x, trans_y, 0.0)) ;
      tf2::Quaternion qa1;
      qa1.setRPY(0.0, 0.0, trans_z);
      maptobaselink.setRotation(qa1);// Transform from the leader map to the leader base_link.

      baselinktoslave.setOrigin(tf2::Vector3(slave_y, -slave_x, 0.0));
      tf2::Quaternion qa2;
      qa2.setRPY(0.0, 0.0, 0.0);
      baselinktoslave.setRotation(qa2);// Transform from leader base_link to the desired follower position.

      maptoslave = maptobaselink*baselinktoslave;// Compute leader-map-to-desired-slave from maptobaselink and baselinktoslave.
      tf2::Transform _baselinktomap;// Transform from follower base_link to leader map.
      tf2::fromMsg(transformSM2.transform, _baselinktomap);
      _baselinktoslave = _baselinktomap*maptoslave;// Compute follower-base_link-to-desired-slave from _baselinktomap and maptoslave.

      double angular_z1 ;
      angular_z1 = tf2::getYaw(transformSM1.transform.rotation);// Obtain follower heading.

      // Follower error relative to its desired pose.
      e_linear_x =_baselinktoslave.getOrigin().x();       // X error along the robot's forward/reverse direction.
      e_linear_y =_baselinktoslave.getOrigin().y();       // Y error along the robot's lateral direction.
      e_angular_z = tf2::getYaw(_baselinktoslave.getRotation());       // Heading error.

      // angular_turn corrects the desired follower heading during a leader turn so it follows the tangent to the follower's circular trajectory.
      if(fabs(odom_linear_x/odom_angular_z)<5.0)angular_turn = atan2(slave_y,slave_x+odom_linear_x/odom_angular_z);// The source treats odom_linear_x/odom_angular_z < 5.0 as turning.
      else angular_turn = atan2(slave_y,slave_x);// Above 5.0, the source treats motion as straight, avoiding very large ratio values affecting angular_turn.
      if(fabs(odom_angular_z)>min_vel_theta)// During a leader turn, correct the desired heading to the tangent of the follower trajectory.
      {
         if(slave_x>0 && slave_y>=0)
        {
          if(odom_angular_z>0)e_angular_z=e_angular_z+angular_turn;
          else e_angular_z=e_angular_z-3.14+angular_turn;
        }
        else if(slave_x<=0 && slave_y>=0)
        {
          if(odom_angular_z>0)e_angular_z=e_angular_z+angular_turn;
          else e_angular_z=e_angular_z+angular_turn-3.14;
        }
        else if(slave_x<0 && slave_y<0)
        {
          if(odom_angular_z>=0)e_angular_z=e_angular_z+angular_turn;
          else e_angular_z=e_angular_z+3.14+angular_turn;
        }
        else if(slave_x>=0 && slave_y<0)
        {
          if(odom_angular_z>0)e_angular_z=e_angular_z+angular_turn;
          else e_angular_z=e_angular_z+3.14+angular_turn;
        }
        if(e_angular_z>4.71 && e_angular_z<7.85)e_angular_z=e_angular_z-6.28;
        if(e_angular_z<-4.71 && e_angular_z>-7.85)e_angular_z=e_angular_z+6.28;
      }

      printf("Deviation: (e_x = %f e_y = %f e_z =%f)\n",e_linear_x,e_linear_y,e_angular_z);
      // Calculate follower linear velocity.
      if(fabs(odom_linear_x/odom_angular_z)<5.0)// odom_linear_x/odom_angular_z < 5.0 is treated as non-straight motion.
      {
        double d_r;                             // d_r is the difference between the leader and desired follower turning radii.
        if(slave_x+odom_linear_x/odom_angular_z>=0)
        {
          d_r = sqrt(pow(slave_x+odom_linear_x/odom_angular_z,2)+pow(slave_y,2))-odom_linear_x/odom_angular_z;
        }
        else
        {
          d_r = -sqrt(pow(slave_x+odom_linear_x/odom_angular_z,2)+pow(slave_y,2))-odom_linear_x/odom_angular_z;
        }
        vel_msg.linear.x = (odom_linear_x+odom_angular_z*d_r)*fabs(cos(e_angular_z))+k_v*e_linear_x; // Using v/w=r and equal leader/follower angular velocities:
                                    // v_follower/w_follower = (odom_linear_x + odom_angular_z*d_r)/odom_angular_z = leader_radius + d_r = follower_radius.
      }
      else
      {
        vel_msg.linear.x = odom_linear_x+k_v*e_linear_x; // For straight motion, follower velocity equals leader velocity plus longitudinal correction.
      }
      float _k_a=k_a;
      float _k_l=k_l;
      if(vel_msg.linear.x<-min_vel_x)// Reverse motion uses opposite correction signs from forward motion.
      {
        if(fabs(odom_angular_z)>min_vel_theta)_k_a=-k_a;// The straight-motion _k_a parameter is positive.
        _k_l=-k_l;
      }
      // Calculate follower angular velocity.
      vel_msg.angular.z = odom_angular_z+_k_l*e_linear_y+_k_a*sin(e_angular_z);// Follower angular velocity combines the leader angular-velocity term, lateral correction and heading correction; retain the original formula.
    }
    else if(multi_mode==2)
    {
      try
      {
        transformSM2 = buffer1.lookupTransform("map", "base_link",tf2::TimePoint());
      }
      catch (tf2::TransformException ex)
      {
        RCLCPP_INFO(nh->get_logger(), "transform lookup unsuccessful");
        rclcpp::Rate(1).sleep();
        continue;
      }

      double angular_z2 ;
      angular_z2 = tf2::getYaw(transformSM2.transform.rotation);// Read follower heading angular_z2.

      e_linear_x = trans_x-transformSM2.transform.translation.x+slave_y;      // X error along the robot's forward/reverse direction.
      e_linear_y = trans_y-transformSM2.transform.translation.y-slave_x;       // Y error along the robot's lateral direction.
      e_angular_z = trans_z-angular_z2;                                                  // Heading error.
      printf("Deviation: (e_x = %f e_y = %f e_z =%f)\n",e_linear_x,e_linear_y,e_angular_z);

      vel_msg.linear.x = odom_linear_x+k_v*e_linear_x*cos(angular_z2)+k_v*e_linear_y*sin(angular_z2); // Use angular_z2 to correct X/Y error through speed; for a zero heading, cos(0)=1 and speed corrects X error.
      float _k_a=k_a;
      float _k_l=k_l;
      if(vel_msg.linear.x<-min_vel_x)// Reverse motion requires the opposite steering correction from forward motion; e.g. a robot right of its target steers left going forward and right reversing.
      {
        _k_l=-k_l;
      }
      // While imitating the leader, use angular_z2 to correct follower X/Y/heading errors.
      vel_msg.angular.z = odom_angular_z+0.5*_k_l*e_linear_y*cos(angular_z2)-0.5*_k_l*e_linear_x*sin(angular_z2)+_k_a*sin(e_angular_z);
    }

    // Velocity limits.
    if(vel_msg.linear.x > max_vel_x)
      vel_msg.linear.x=max_vel_x;
    else if(vel_msg.linear.x < -max_vel_x)
      vel_msg.linear.x=-max_vel_x;
    if(fabs(vel_msg.linear.x) < min_vel_x)
      vel_msg.linear.x=0;
    if(vel_msg.angular.z > max_vel_theta)
      vel_msg.angular.z=max_vel_theta;
    else if(vel_msg.angular.z < -max_vel_theta)
      vel_msg.angular.z=-max_vel_theta;
    if(fabs(vel_msg.angular.z) < min_vel_theta)
      vel_msg.angular.z=0;

    cmd_vel_Pub->publish(vel_msg);
    rclcpp::spin_some(nh);
    rate.sleep();
  }

  return 0;
};
