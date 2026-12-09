# wheeltec_path_follow

Record a path and follow it with pure-pursuit or Nav2-based execution branches.

## Scope and status

ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903. Package version: `0.0.0`. LucSys model mapping: **Unknown** unless the shared compatibility matrix explicitly confirms it.

`SOURCE_AVAILABLE`, `DOCUMENTED`. Static preparation checks are recorded in the shared validation summary. `BUILD_VERIFIED`, `RUNTIME_VERIFIED`, `HARDWARE_VERIFIED`: **not established**. Factory preinstallation: **Unknown**.

Requires odometry/map frames, the original Position interface and appropriate obstacle feedback. File paths and mode selection must be checked before motion.

## Dependencies and installation

Shared setup: [Quick Start](../../Guides/Quick_Start.md). Select packages for your platform; do not build all platform-specific examples indiscriminately.

Repository-provided dependencies: `simple_follower_ros2`, `turn_on_wheeltec_robot`.

Declared/build/launch dependencies outside this selection: `ament_cmake`, `ament_index_python`, `ament_lint_auto`, `ament_lint_common`, `geometry_msgs`, `launch`, `launch_ros`, `nav2_msgs`, `nav2_simple_commander`, `nav_msgs`, `rclcpp`, `rclcpp_action`, `rclpy`, `rosidl_default_generators`, `rosidl_default_runtime`, `sensor_msgs`, `serial`, `std_msgs`, `std_srvs`, `tf2`, `tf2_geometry_msgs`, `tf2_ros`, `tf_transformations`, `visualization_msgs`. Launch dependencies include optional sensor/platform branches; choose the branch before installing. Resolve official ROS packages through the matching ROS distribution, and obtain board SDKs from their rights holders.

Additional imported Python modules: `ament_index_python`, `geometry_msgs`, `launch`, `launch_ros`, `nav2_simple_commander`, `nav_msgs`, `rclpy`, `std_msgs`. Not all Python names are ROS package or pip distribution names; `cv2` is OpenCV, `yaml` is PyYAML, `PIL` is Pillow and `serial` is pyserial. Do not install similarly named unverified packages.

After provisioning the dependencies in a reviewed ROS 2 workspace:

```bash
colcon build --symlink-install --packages-up-to wheeltec_path_follow
source install/setup.bash
```

This is an installation recipe, not a claim that a ROS build was performed locally.

## Entry points

- `ros2 run wheeltec_path_follow save_path`
- `ros2 run wheeltec_path_follow pure_pursuit`
- [launch/follow_path.launch.py](launch/follow_path.launch.py) — `ros2 launch wheeltec_path_follow follow_path.launch.py`; inspect its arguments and prerequisites first.
- [launch/save_path.launch.py](launch/save_path.launch.py) — `ros2 launch wheeltec_path_follow save_path.launch.py`; inspect its arguments and prerequisites first.

These commands can start motion, sensors or network clients. First inspect launch choices, command ownership and frames; use controlled testing with the actual robot configuration.

## Interfaces and configuration

The following table traces endpoint construction to the retained source. Expressions are literal source expressions, including dynamically configured names; it is not a runtime-discovered topic list.

| Source | Endpoint construction |
|---|---|
| [scripts/follow_path.py:57](scripts/follow_path.py#L57) | `create_publisher: Path, 'followpath', QoSProfile(depth=10)` |
| [scripts/follow_path.py:58](scripts/follow_path.py#L58) | `create_publisher: Path, 'waypoints', QoSProfile(depth=10)` |
| [scripts/follow_path.py:59](scripts/follow_path.py#L59) | `create_subscription: Bool, 'arrival', arrival_callback` |
| [src/save_path.cpp:26](src/save_path.cpp#L26) | `C++ endpoint: auto pub_ = node->create_publisher<nav_msgs::msg::Path>("followpath", 10);` |
| [src/pure_pursuit.cpp:111](src/pure_pursuit.cpp#L111) | `C++ endpoint: pub_vel_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);` |
| [src/pure_pursuit.cpp:112](src/pure_pursuit.cpp#L112) | `C++ endpoint: pub_marker_ = this->create_publisher<visualization_msgs::msg::Marker>("lookahead", 10);` |
| [src/pure_pursuit.cpp:113](src/pure_pursuit.cpp#L113) | `C++ endpoint: pub_arrival = this->create_publisher<std_msgs::msg::Bool>("arrival", 10);` |
| [src/pure_pursuit.cpp:114](src/pure_pursuit.cpp#L114) | `C++ endpoint: sub_path_ = this->create_subscription<nav_msgs::msg::Path>("/waypoints", 5,std::bind(&PurePursuit::waypoints_listener, this,std::placeholders::_1));` |
| [src/pure_pursuit.cpp:115](src/pure_pursuit.cpp#L115) | `C++ endpoint: sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>("/odom_combined", 5,std::bind(&PurePursuit::cmd_generator, this,std::placeholders::_1));` |
| [src/pure_pursuit.cpp:116](src/pure_pursuit.cpp#L116) | `C++ endpoint: current_position_sub = this->create_subscription<turn_on_wheeltec_robot::msg::Position>("object_tracker/current_position", 5,std::bind(&PurePursuit::current_position_Callback, this,std::placeholders::_1));` |

Remaining original absolute-path references (review/override or edit a local configuration before use): `launch/follow_path.launch.py:15`, `launch/save_path.launch.py:14`, `scripts/follow_path.py:60`, `src/save_path.cpp:24`. Paths are retained where changing them could alter application behavior; no workstation layout is promised.

Sample maps, calibration, frames, gains, battery thresholds and sensor values are source examples. They have not been tuned for another chassis. Runtime prompts and interface string values retain their original language where translation would change behavior.

## Maintenance and usage

Maintained by LucSys Robotics. See [NOTICE.md](NOTICE.md), the [Software Usage policy](../../../SOFTWARE_USE_POLICY.md) and [technical changes](../../Guides/Preparation_Changes.md). Original third-party licenses and attribution remain applicable. Source availability does not establish hardware compatibility, safety or preinstallation.
