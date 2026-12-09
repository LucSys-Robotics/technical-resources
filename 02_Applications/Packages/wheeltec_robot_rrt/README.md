# wheeltec_robot_rrt

RRT frontier exploration, filtering/assignment, navigation integration and color-box behavior/action examples.

## Scope and status

ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903. Package version: `0.0.0`. LucSys model mapping: **Unknown** unless the shared compatibility matrix explicitly confirms it.

`SOURCE_AVAILABLE`, `DOCUMENTED`. Static preparation checks are recorded in the shared validation summary. `BUILD_VERIFIED`, `RUNTIME_VERIFIED`, `HARDWARE_VERIFIED`: **not established**. Factory preinstallation: **Unknown**.

Requires wheeltec_rrt_msg, Nav2/BehaviorTree.CPP v3, OpenCV and a live map. Box picking additionally requires the actual manipulator/action implementation; the application does not establish arm compatibility.

## Dependencies and installation

Shared setup: [Quick Start](../../Guides/Quick_Start.md). Select packages for your platform; do not build all platform-specific examples indiscriminately.

Repository-provided dependencies: `turn_on_wheeltec_robot`, `wheeltec_nav2`, `wheeltec_rrt_msg`, `wheeltec_slam_toolbox`.

Declared/build/launch dependencies outside this selection: `action_msgs`, `ament_cmake`, `ament_index_python`, `ament_lint_auto`, `ament_lint_common`, `behaviortree_cpp_v3`, `cv_bridge`, `filters`, `geometry_msgs`, `image_proc`, `image_transport`, `laser_geometry`, `launch`, `launch_ros`, `nav2_amcl`, `nav2_behavior_tree`, `nav2_behaviors`, `nav2_bt_navigator`, `nav2_common`, `nav2_controller`, `nav2_lifecycle_manager`, `nav2_map_server`, `nav2_msgs`, `nav2_planner`, `nav2_smoother`, `nav2_util`, `nav2_waypoint_follower`, `nav_msgs`, `python3-opencv`, `python3-yaml`, `rclcpp`, `rclcpp_action`, `rclcpp_components`, `rtabmap_ros`, `sandwich_bot_2_0_control`, `sensor_msgs`, `slam_toolbox`, `std_msgs`, `stereo_image_proc`, `tf2_geometry_msgs`, `tf2_ros`, `visualization_msgs`. Launch dependencies include optional sensor/platform branches; choose the branch before installing. Resolve official ROS packages through the matching ROS distribution, and obtain board SDKs from their rights holders.

Additional imported Python modules: `action_msgs`, `ament_index_python`, `cv2`, `geometry_msgs`, `launch`, `launch_ros`, `nav2_common`, `nav2_msgs`, `rclpy`, `robot_navigator`, `yaml`. Not all Python names are ROS package or pip distribution names; `cv2` is OpenCV, `yaml` is PyYAML, `PIL` is Pillow and `serial` is pyserial. Do not install similarly named unverified packages.

After provisioning the dependencies in a reviewed ROS 2 workspace:

```bash
colcon build --symlink-install --packages-up-to wheeltec_robot_rrt
source install/setup.bash
```

This is an installation recipe, not a claim that a ROS build was performed locally.

## Entry points

- `ros2 run wheeltec_robot_rrt robot_picker`
- `ros2 run wheeltec_robot_rrt find_robot_action_server`
- `ros2 run wheeltec_robot_rrt pick_robot_action_server`
- `ros2 run wheeltec_robot_rrt wait_for_fin`
- `ros2 run wheeltec_robot_rrt local_rrt`
- `ros2 run wheeltec_robot_rrt global_rrt`
- `ros2 run wheeltec_robot_rrt filter`
- `ros2 run wheeltec_robot_rrt assigner`
- `ros2 run wheeltec_robot_rrt robot_pose_publisher`
- [launch/navigation/nav2_navigation_launch.py](launch/navigation/nav2_navigation_launch.py) — `ros2 launch wheeltec_robot_rrt nav2_navigation_launch.py`; inspect its arguments and prerequisites first.
- [launch/navigation/nav2_bringup_launch.py](launch/navigation/nav2_bringup_launch.py) — `ros2 launch wheeltec_robot_rrt nav2_bringup_launch.py`; inspect its arguments and prerequisites first.
- [launch/navigation/nav2_slam_launch.py](launch/navigation/nav2_slam_launch.py) — `ros2 launch wheeltec_robot_rrt nav2_slam_launch.py`; inspect its arguments and prerequisites first.
- [launch/navigation/nav2_localization_launch.py](launch/navigation/nav2_localization_launch.py) — `ros2 launch wheeltec_robot_rrt nav2_localization_launch.py`; inspect its arguments and prerequisites first.
- [launch/rrt_exploration/rrt_assigner.launch.py](launch/rrt_exploration/rrt_assigner.launch.py) — `ros2 launch wheeltec_robot_rrt rrt_assigner.launch.py`; inspect its arguments and prerequisites first.
- [launch/rrt_exploration/rrt_exploration.launch.py](launch/rrt_exploration/rrt_exploration.launch.py) — `ros2 launch wheeltec_robot_rrt rrt_exploration.launch.py`; inspect its arguments and prerequisites first.
- [launch/rrt_exploration/wheeltec_rrt_slam.launch.py](launch/rrt_exploration/wheeltec_rrt_slam.launch.py) — `ros2 launch wheeltec_robot_rrt wheeltec_rrt_slam.launch.py`; inspect its arguments and prerequisites first.
- [launch/rrt_exploration/action_servers.launch.py](launch/rrt_exploration/action_servers.launch.py) — `ros2 launch wheeltec_robot_rrt action_servers.launch.py`; inspect its arguments and prerequisites first.

These commands can start motion, sensors or network clients. First inspect launch choices, command ownership and frames; use controlled testing with the actual robot configuration.

## Interfaces and configuration

The following table traces endpoint construction to the retained source. Expressions are literal source expressions, including dynamically configured names; it is not a runtime-discovered topic list.

| Source | Endpoint construction |
|---|---|
| [scripts/boundary_publisher.py:13](scripts/boundary_publisher.py#L13) | `create_publisher: PointStamped, 'clicked_point', 10` |
| [scripts/robot_navigator.py:28](scripts/robot_navigator.py#L28) | `ActionClient: self, FollowWaypoints, 'FollowWaypoints'` |
| [scripts/robot_navigator.py:29](scripts/robot_navigator.py#L29) | `ActionClient: self, NavigateToPose, 'navigate_to_pose'` |
| [scripts/robot_navigator.py:129](scripts/robot_navigator.py#L129) | `create_client: ManageLifecycleNodes, srv_name` |
| [src/find_robot_action_server.cpp:30](src/find_robot_action_server.cpp#L30) | `C++ endpoint: this->action_server_ = rclcpp_action::create_server<FindColouredBox>(` |
| [src/find_robot_action_server.cpp:37](src/find_robot_action_server.cpp#L37) | `C++ endpoint: box_pickup_position_sub = this->create_subscription<geometry_msgs::msg::PoseStamped>(` |
| [src/find_robot_action_server.cpp:39](src/find_robot_action_server.cpp#L39) | `C++ endpoint: assigned_frontier_goal_sub = this->create_subscription<geometry_msgs::msg::PoseStamped>(` |
| [src/find_robot_action_server.cpp:42](src/find_robot_action_server.cpp#L42) | `C++ endpoint: this->action_client_ = rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(this, "navigate_to_pose");` |
| [src/pick_robot_action_server.cpp:25](src/pick_robot_action_server.cpp#L25) | `C++ endpoint: this->action_server_ = rclcpp_action::create_server<PickColouredBox>(` |
| [src/pick_robot_action_server.cpp:32](src/pick_robot_action_server.cpp#L32) | `C++ endpoint: box_deleter_client = this->create_client<wheeltec_rrt_msg::srv::DeleteShape>("delete_shape");` |
| [src/robot_pose_publisher.cpp:21](src/robot_pose_publisher.cpp#L21) | `C++ endpoint: lidar_camera_fusion_sub = this->create_subscription<sensor_msgs::msg::PointCloud2>(lidar_camera_fusion_sub_topic, 10, std::bind(&BoxPickupPosePublisher::lidar_camera_fusion_sub_topic_callback, this, _1));` |
| [src/robot_pose_publisher.cpp:22](src/robot_pose_publisher.cpp#L22) | `C++ endpoint: box_pickup_pose_pub =  this->create_publisher<geometry_msgs::msg::PoseStamped>(box_pickup_pose_pub_topic,10);` |
| [src/robot_picker.cpp:54](src/robot_picker.cpp#L54) | `C++ endpoint: auto navigation_action_client_ = rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>( node, "navigate_to_pose");` |
| [src/rrt_exploration/global_rrt.cpp:29](src/rrt_exploration/global_rrt.cpp#L29) | `C++ endpoint: map_subscription_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(` |
| [src/rrt_exploration/global_rrt.cpp:32](src/rrt_exploration/global_rrt.cpp#L32) | `C++ endpoint: rviz_subscription_ = this->create_subscription<geometry_msgs::msg::PointStamped>(` |
| [src/rrt_exploration/global_rrt.cpp:35](src/rrt_exploration/global_rrt.cpp#L35) | `C++ endpoint: targets_pub =  this->create_publisher<geometry_msgs::msg::PointStamped>(targets_pub_topic,10);` |
| [src/rrt_exploration/global_rrt.cpp:36](src/rrt_exploration/global_rrt.cpp#L36) | `C++ endpoint: marker_pub =  this->create_publisher<visualization_msgs::msg::Marker>(marker_pub_topic,10);` |
| [src/rrt_exploration/assigner.cpp:30](src/rrt_exploration/assigner.cpp#L30) | `C++ endpoint: map_subscription_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(` |
| [src/rrt_exploration/assigner.cpp:33](src/rrt_exploration/assigner.cpp#L33) | `C++ endpoint: frontiers_subscription_ = this->create_subscription<wheeltec_rrt_msg::msg::PointArray>(` |
| [src/rrt_exploration/robot.cpp:35](src/rrt_exploration/robot.cpp#L35) | `C++ endpoint: goal_pose_pub= nodePtr->create_publisher<geometry_msgs::msg::PoseStamped>("/assigned_frontier_goal",10);` |
| [src/rrt_exploration/filter.cpp:35](src/rrt_exploration/filter.cpp#L35) | `C++ endpoint: map_subscription_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(` |
| [src/rrt_exploration/filter.cpp:38](src/rrt_exploration/filter.cpp#L38) | `C++ endpoint: global_map_subscriber = this->create_subscription<nav_msgs::msg::OccupancyGrid>(` |
| [src/rrt_exploration/filter.cpp:41](src/rrt_exploration/filter.cpp#L41) | `C++ endpoint: frontiers_subscription_ =  this->create_subscription<geometry_msgs::msg::PointStamped>(` |
| [src/rrt_exploration/filter.cpp:48](src/rrt_exploration/filter.cpp#L48) | `C++ endpoint: rviz_unfiltered_centroids_publisher = this->create_publisher<visualization_msgs::msg::Marker>(rviz_unfiltered_centroids_publisher_topic,10);` |
| [src/rrt_exploration/filter.cpp:49](src/rrt_exploration/filter.cpp#L49) | `C++ endpoint: rviz_filtered_centroids_publisher = this->create_publisher<visualization_msgs::msg::Marker>(rviz_filtered_centroids_publisher_topic,10);` |
| [src/rrt_exploration/filter.cpp:50](src/rrt_exploration/filter.cpp#L50) | `C++ endpoint: filtered_goal_points_publisher = this->create_publisher<wheeltec_rrt_msg::msg::PointArray>(filtered_goal_points_publisher_topic,10);` |
| [src/rrt_exploration/local_rrt.cpp:33](src/rrt_exploration/local_rrt.cpp#L33) | `C++ endpoint: map_subscription_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(` |
| [src/rrt_exploration/local_rrt.cpp:36](src/rrt_exploration/local_rrt.cpp#L36) | `C++ endpoint: rviz_subscription_ = this->create_subscription<geometry_msgs::msg::PointStamped>(` |
| [src/rrt_exploration/local_rrt.cpp:39](src/rrt_exploration/local_rrt.cpp#L39) | `C++ endpoint: detected_frontiers_pub =  this->create_publisher<geometry_msgs::msg::PointStamped>(detected_frontiers_pub_topic,10);` |
| [src/rrt_exploration/local_rrt.cpp:40](src/rrt_exploration/local_rrt.cpp#L40) | `C++ endpoint: marker_pub =  this->create_publisher<visualization_msgs::msg::Marker>(marker_pub_topic,10);` |
| [src/rrt_exploration/wait_for_fin.cpp:40](src/rrt_exploration/wait_for_fin.cpp#L40) | `C++ endpoint: back_pub = this->create_publisher<geometry_msgs::msg::PoseStamped>("/goal_pose", 1);` |
| [src/rrt_exploration/wait_for_fin.cpp:41](src/rrt_exploration/wait_for_fin.cpp#L41) | `C++ endpoint: rrt_flag_pub = this->create_publisher<std_msgs::msg::Int8>("rrt_flag", 1);` |
| [src/rrt_exploration/wait_for_fin.cpp:42](src/rrt_exploration/wait_for_fin.cpp#L42) | `C++ endpoint: overmap_flag_pub = this->create_publisher<std_msgs::msg::Int8>("overmap_flag", 1);` |
| [src/rrt_exploration/wait_for_fin.cpp:46](src/rrt_exploration/wait_for_fin.cpp#L46) | `C++ endpoint: odom_sub = this->create_subscription<nav_msgs::msg::Odometry>(` |
| [src/rrt_exploration/wait_for_fin.cpp:49](src/rrt_exploration/wait_for_fin.cpp#L49) | `C++ endpoint: start_sub = this->create_subscription<geometry_msgs::msg::PointStamped>(` |

Configuration files: [config/rtabmap.yaml](config/rtabmap.yaml), [config/ekf.yaml](config/ekf.yaml), [config/nav2_params.yaml](config/nav2_params.yaml), [config/exploration_params.yaml](config/exploration_params.yaml).

Sample maps, calibration, frames, gains, battery thresholds and sensor values are source examples. They have not been tuned for another chassis. Runtime prompts and interface string values retain their original language where translation would change behavior.

## Maintenance and usage

Maintained by LucSys Robotics. See [NOTICE.md](NOTICE.md), the [Software Usage policy](../../../SOFTWARE_USE_POLICY.md) and [technical changes](../../Guides/Preparation_Changes.md). Original third-party licenses and attribution remain applicable. Source availability does not establish hardware compatibility, safety or preinstallation.

## Additional integration limits

Two optional, uninstalled Python demos (`box_picker.py`, `nav_to_pose_demo.py`) are isolated from this delivery because they import an unavailable `robot_navigator` / `NavigationResult` API. The installed RRT nodes, C++ behavior/action sources and interfaces remain intact; no API migration was guessed.
