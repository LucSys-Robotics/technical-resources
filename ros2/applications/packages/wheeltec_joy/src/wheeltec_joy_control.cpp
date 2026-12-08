#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_msgs/msg/float64.hpp"
#include<iostream>
using std::placeholders::_1;
using namespace std;
class wheeltec_joy : public rclcpp::Node
{

    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr sub;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub;
    std_msgs::msg::Float64 vlinear_x; // Default value.
    std_msgs::msg::Float64 vlinear_z;
public:
    wheeltec_joy()
: Node ("wheeltec_joy")
{
    RCLCPP_INFO(this->get_logger(),"wheeltec_joy111");
   // Read values from the parameter server.
     flag_mec=0;

   this->declare_parameter<int>("axis_linear", 1);// By default, axes[1] supplies speed.
   this->declare_parameter<int>("axis_angular", 0);   // By default, axes[0] supplies steering.
   this->declare_parameter<double>("v_linear", 0.3); // Default linear speed: 0.3 m/s.
   this->declare_parameter<double>("v_angular", 1);// Default angular speed: 1 rad/s.

   this->get_parameter("axis_linear", axis_linear);
   this->get_parameter("axis_angular", axis_angular);
   this->get_parameter("v_linear", v_linear);
   this->get_parameter("v_angular", v_angular);

   cur_linear_speed = v_linear;     // Initialize the current speed from parameters.
   cur_angular_speed = v_angular;

    pub =  this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    sub =  this->create_subscription<sensor_msgs::msg::Joy>("/joy", 10, std::bind(&wheeltec_joy::callback, this, _1)); // Subscribe to joystick data.

}


private:
    //void callback(const sensor_msgs::msg::Joy::SharedPtr Joy);
    void callback(const sensor_msgs::msg::Joy::SharedPtr Joy)   // Button-value callback.
         {
           double vangle_key,linera_key;
           geometry_msgs::msg::Twist v;

           // Joystick A: axes[1] controls forward/reverse.
           linera_key = Joy->axes[axis_linear];
           // Joystick B: axes[3] controls steering.
           vangle_key = Joy->axes[axis_angular];

           // Calculate the interval since the previous callback to throttle repeated speed changes while held.
           rclcpp::Time now = this->get_clock()->now();
           double dt = 0.0;
           if(last_time.nanoseconds() > 0)
             dt = (now - last_time).seconds();
           last_time = now;

           // Throttle triggers axes[2]/axes[5]: released value 1.0, fully pressed value -1.0.
           // While held, trigger every repeat_interval seconds, changing speed by 0.02 m/s each time.
           bool acce_pressed = (Joy->axes[2] < trigger_threshold);   // Pressing axes[2] increases speed.
           bool decel_pressed = (Joy->axes[5] < trigger_threshold);  // Pressing axes[5] decreases speed.

           if(acce_pressed)
           {
             if(!last_acce_pressed) acce_timer = 0.0;        // Trigger once immediately on the initial press.
             else acce_timer += dt;
             if(acce_timer >= repeat_interval || !last_acce_pressed)
             {
               cur_linear_speed += linear_step_inc;
               acce_timer = 0.0;
             }
           }
           else acce_timer = 0.0;

           if(decel_pressed)
           {
             if(!last_decel_pressed) decel_timer = 0.0;      // Trigger once immediately on the initial press.
             else decel_timer += dt;
             if(decel_timer >= repeat_interval || !last_decel_pressed)
             {
               cur_linear_speed -= linear_step_inc;
               if(cur_linear_speed < 0) cur_linear_speed = 0;
               decel_timer = 0.0;
             }
           }
           else decel_timer = 0.0;

           last_acce_pressed = acce_pressed;
           last_decel_pressed = decel_pressed;

           // Steering speed adjustment: buttons[4]/buttons[5], digital values 0/1.
           // While held, trigger every repeat_interval seconds, changing angular speed by 0.1 rad/s each time.
           bool turn_acce_pressed  = (Joy->buttons[4] == 1);
           bool turn_decel_pressed = (Joy->buttons[5] == 1);

           if(turn_acce_pressed)
           {
             if(!last_turn_acce_pressed) turn_acce_timer = 0.0;
             else turn_acce_timer += dt;
             if(turn_acce_timer >= repeat_interval || !last_turn_acce_pressed)
             {
               cur_angular_speed += angular_step_inc;
               turn_acce_timer = 0.0;
             }
           }
           else turn_acce_timer = 0.0;

           if(turn_decel_pressed)
           {
             if(!last_turn_decel_pressed) turn_decel_timer = 0.0;
             else turn_decel_timer += dt;
             if(turn_decel_timer >= repeat_interval || !last_turn_decel_pressed)
             {
               cur_angular_speed -= angular_step_inc;
               if(cur_angular_speed < 0) cur_angular_speed = 0;
               turn_decel_timer = 0.0;
             }
           }
           else turn_decel_timer = 0.0;

           last_turn_acce_pressed  = turn_acce_pressed;
           last_turn_decel_pressed = turn_decel_pressed;

           // Clamp both current linear and angular speeds to max_total_speed.
           if(cur_linear_speed > max_total_speed) cur_linear_speed = max_total_speed;
           if(cur_angular_speed > max_total_speed) cur_angular_speed = max_total_speed;

           double cur_linear = cur_linear_speed;
           double cur_angular = cur_angular_speed;

           // Determine forward/reverse direction.
           if(linera_key>0)
           {
               dir=1;
               vlinear_x.data=cur_linear;
           }
           else if(linera_key<0)
           {
              dir=-1;
              vlinear_x.data=-cur_linear;
           }
           else
           {
            dir=1;
            vlinear_x.data=0;
           }
           // Determine steering direction: positive is left, negative is right.
           if(vangle_key>0)       vlinear_z.data=cur_angular;
           else if(vangle_key<0)  vlinear_z.data=-cur_angular;
           else vlinear_z.data=0;
           // Process the data.
           if(Joy->buttons[1]==1) // Press B to select Mecanum mode, allowing lateral movement.
             flag_mec=1;
           if(Joy->buttons[0]==1) // Press A to restore normal steering mode.
             flag_mec=0;
           if(flag_mec)
           {
             v.linear.y=vlinear_z.data;
             v.linear.x = vlinear_x.data;
             v.angular.z=0;
           }
           else
           {
           v.linear.x = vlinear_x.data;
           v.angular.z = dir*vlinear_z.data;
           }
           pub->publish(v);
        }


    // Initial robot speed.
    double v_linear=0.3;
    double v_angular=0.5;
    // Joystick button values.
    int axis_angular,axis_linear;
    int dir,flag_mec;

    // Current throttle/steering speed: initialized from the base values; adjustable between zero and max_total_speed.
    double cur_linear_speed=0.3;
    double cur_angular_speed=0.5;
    const double linear_step_inc=0.02;   // Each trigger changes speed by 0.02 m/s.
    const double angular_step_inc=0.05;   // Each trigger changes angular speed by 0.02 rad/s.
    const double trigger_threshold=0.5;  // Trigger-press threshold; released is 1.0 and fully pressed is -1.0.
    const double repeat_interval=0.15;   // Repeat interval while holding the button, in seconds.
    const double max_total_speed=1.0;    // Linear/angular speed limits; both at most 1.0 in this source.

    // State for edge detection and held-button timing.
    bool last_acce_pressed=false;
    bool last_decel_pressed=false;
    bool last_turn_acce_pressed=false;
    bool last_turn_decel_pressed=false;
    double acce_timer=0.0;
    double decel_timer=0.0;
    double turn_acce_timer=0.0;
    double turn_decel_timer=0.0;
    rclcpp::Time last_time;

};


int main(int argc, char * argv[]){
    rclcpp::init(argc, argv);
    printf("joy_control\n");
    rclcpp::spin(std::make_shared<wheeltec_joy>());
    return 0;
}
