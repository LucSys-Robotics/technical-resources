#ifndef LIDAR_FUSION_HPP_
#define LIDAR_FUSION_HPP_

#include <memory>
#include <string>
#include <cstdint>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>

/* Subscribe to two 2D LaserScan streams and fuse a 360-degree LaserScan. Topic names, frame_id and both scanners' rotations and XY offsets into the robot base frame are configurable through parameters/launch. */
class LidarFusion : public rclcpp::Node
{
public:
  explicit LidarFusion(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~LidarFusion() override = default;

private:
  /* Synchronization policy. */
  using SyncPolicy = message_filters::sync_policies::ApproximateTime<
      sensor_msgs::msg::LaserScan,
      sensor_msgs::msg::LaserScan>;

  /* ROS interfaces. */
  message_filters::Subscriber<sensor_msgs::msg::LaserScan> scan1_sub_;   // /scan1
  message_filters::Subscriber<sensor_msgs::msg::LaserScan> scan2_sub_;   // /scan2
  std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> scans_sync_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr fused_scan_pub_; // /scan

  /* Parameters. */
  std::string frame_id_;
  std::string fused_topic_;   // Published topic; default "scan".
  std::string scan1_topic_;
  std::string scan2_topic_;

  double  lidar1_angle_deg_{0.0};   // LiDAR 1 rotation, in degrees.
  double  lidar1_x_offset_m_{0.0};  // LiDAR 1 X translation, in meters.
  double  lidar1_y_offset_m_{0.0};  // LiDAR 1 Y translation, in meters.
  double  lidar2_angle_deg_{0.0};   // LiDAR 2 rotation.
  double  lidar2_x_offset_m_{0.0};  // LiDAR 2 X translation.
  double  lidar2_y_offset_m_{0.0};  // LiDAR 2 Y translation.

  /* Runtime cache. */
  double   angle_increment_rad_{0.0};   // Angular resolution per beam, in radians.
  size_t   bucket_count_{0};            // Number of bins covering 360 degrees.
  uint64_t published_count_{0};         // Number of published fused frames.
  bool has_received_scans_ = false;
  rclcpp::TimerBase::SharedPtr monitor_timer_;
  /* Callback. */
  void fuseScans(const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan1,
                 const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan2);
};

#endif
