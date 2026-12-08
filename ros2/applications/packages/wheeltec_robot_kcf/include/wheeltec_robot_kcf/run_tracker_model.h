#ifndef RUN_TRACKER_H_
#define RUN_TRACKER_H_

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include "kcftracker.h"
#include "PID.h"

class ImageConverter : public rclcpp::Node
{
public:
    /* Constructor: initial bounding-box upper-left (x1,y1) and lower-right (x2,y2). */
    ImageConverter();

    ~ImageConverter();

    void Reset();      // Reset tracking.
    void Cancel();     // Exit cleanup.
    void PIDcallback();

private:
    void imageCb(const sensor_msgs::msg::Image::SharedPtr msg);
    void depthCb(const sensor_msgs::msg::Image::SharedPtr msg);

    /* ROS interfaces. */
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr     image_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr   vel_pub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr  rgb_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr  depth_sub_;

    /* Tracker and PID. */
    KCFTracker tracker{false, true, true, false};   // Fixed parameters.
    PID* linear_PID_;
    PID* angular_PID_;

    /* State variables. */
    cv::Rect selectRect_;           // Target bounding box.
    cv::Rect result_;               // Tracking result.
    cv::Mat  rgb_img_;              // Current image frame.
    bool     bBeginKCF_      = false;
    bool     enable_depth_   = false;
    float    targetDist_     = 1.0f;
    float    linear_speed_   = 0.0f;
    float    rotation_speed_ = 0.0f;
    float    dist_val_[5]    = {0};

    /* Constants. */
    static constexpr int IMG_W = 640;
    static constexpr int IMG_H = 480;
    const char* RGB_WINDOW = "KCF_RGB";
    const char* DEPTH_WINDOW = "KCF_RGB";
};

#endif  // RUN_TRACKER_H_
