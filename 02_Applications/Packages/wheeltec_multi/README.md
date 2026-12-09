# wheeltec_multi

Leader/follower formation and obstacle-related follower nodes with original TF/network assumptions.

## Scope and status

ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903. Package version: `0.0.0`. LucSys model mapping: **Unknown** unless the shared compatibility matrix explicitly confirms it.

`SOURCE_AVAILABLE`, `DOCUMENTED`. Static preparation checks are recorded in the shared validation summary. `BUILD_VERIFIED`, `RUNTIME_VERIFIED`, `HARDWARE_VERIFIED`: **not established**. Factory preinstallation: **Unknown**.

Requires consistent frames, clocks, namespace/network configuration and compatible localization. The optional credential-bearing SSH convenience script is excluded; local ROS nodes and launch files remain. Shell helpers are examples requiring review, not installers to run blindly.

## Dependencies and installation

Shared setup: [Quick Start](../../Guides/Quick_Start.md). Select packages for your platform; do not build all platform-specific examples indiscriminately.

Repository-provided dependencies: `simple_follower_ros2`, `turn_on_wheeltec_robot`, `wheeltec_nav2`.

Declared/build/launch dependencies outside this selection: `ament_cmake`, `ament_index_python`, `ament_lint_auto`, `ament_lint_common`, `geometry_msgs`, `launch`, `launch_ros`, `nav2_bringup`, `nav2_msgs`, `nav_msgs`, `python3-numpy`, `rclcpp`, `rclcpp_action`, `rclpy`, `rosidl_default_generators`, `rosidl_default_runtime`, `sensor_msgs`, `serial`, `std_msgs`, `std_srvs`, `tf2`, `tf2_geometry_msgs`, `tf2_ros`, `tf_transformations`. Launch dependencies include optional sensor/platform branches; choose the branch before installing. Resolve official ROS packages through the matching ROS distribution, and obtain board SDKs from their rights holders.

Additional imported Python modules: `ament_index_python`, `geometry_msgs`, `launch`, `launch_ros`, `nav_msgs`, `numpy`, `rclpy`, `std_msgs`, `std_srvs`, `tf2_ros`, `tf_transformations`. Not all Python names are ROS package or pip distribution names; `cv2` is OpenCV, `yaml` is PyYAML, `PIL` is Pillow and `serial` is pyserial. Do not install similarly named unverified packages.

After provisioning the dependencies in a reviewed ROS 2 workspace:

```bash
colcon build --symlink-install --packages-up-to wheeltec_multi
source install/setup.bash
```

This is an installation recipe, not a claim that a ROS build was performed locally.

## Entry points

- `ros2 run wheeltec_multi multi_slave`
- `ros2 run wheeltec_multi multi_avoidance`
- [launch/navigation.launch.py](launch/navigation.launch.py) — `ros2 launch wheeltec_multi navigation.launch.py`; inspect its arguments and prerequisites first.
- [launch/wheeltec_slave.launch.py](launch/wheeltec_slave.launch.py) — `ros2 launch wheeltec_multi wheeltec_slave.launch.py`; inspect its arguments and prerequisites first.

These commands can start motion, sensors or network clients. First inspect launch choices, command ownership and frames; use controlled testing with the actual robot configuration.

## Interfaces and configuration

The following table traces endpoint construction to the retained source. Expressions are literal source expressions, including dynamically configured names; it is not a runtime-discovered topic list.

| Source | Endpoint construction |
|---|---|
| [scripts/listen_tfodom.py:19](scripts/listen_tfodom.py#L19) | `create_publisher: Float32MultiArray, 'multfodom', qos` |
| [scripts/set_pose.py:20](scripts/set_pose.py#L20) | `create_publisher: PoseWithCovarianceStamped, '/initialpose', 10` |
| [scripts/set_pose.py:21](scripts/set_pose.py#L21) | `create_publisher: Bool, '/set_initialpose', 10` |
| [scripts/wheeltec_keyboard.py:131](scripts/wheeltec_keyboard.py#L131) | `create_publisher: Twist, 'cmd_vel', qos` |
| [scripts/send_tfodom.py:35](scripts/send_tfodom.py#L35) | `create_subscription: Odometry, 'odom', self.odom_callback` |
| [src/multi_avoidance.cpp:56](src/multi_avoidance.cpp#L56) | `C++ endpoint: auto cmd_vel_Pub = nh->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);` |
| [src/multi_avoidance.cpp:57](src/multi_avoidance.cpp#L57) | `C++ endpoint: auto cmdori_sub = nh->create_subscription<geometry_msgs::msg::Twist>("cmd_vel_ori", 5,cmd_vel_ori_Callback);` |
| [src/multi_avoidance.cpp:58](src/multi_avoidance.cpp#L58) | `C++ endpoint: auto current_position_sub = nh->create_subscription<turn_on_wheeltec_robot::msg::Position>("object_tracker/current_position", 5,current_position_Callback);` |
| [src/slave_tf_listener.cpp:113](src/slave_tf_listener.cpp#L113) | `C++ endpoint: cmd_vel_Pub = nh->create_publisher<geometry_msgs::msg::Twist>("cmd_vel_ori", 10);` |
| [src/slave_tf_listener.cpp:114](src/slave_tf_listener.cpp#L114) | `C++ endpoint: auto vel_sub = nh->create_subscription<std_msgs::msg::Float32MultiArray>("/multfodom", 5,vel_Callback);` |
| [src/slave_tf_listener.cpp:115](src/slave_tf_listener.cpp#L115) | `C++ endpoint: auto multi_mode_sub = nh->create_subscription<std_msgs::msg::Int32>("/multi_mode_topic", 5,multi_mode_Callback);` |
| [src/slave_tf_listener.cpp:116](src/slave_tf_listener.cpp#L116) | `C++ endpoint: auto setpose_sub = nh->create_subscription<std_msgs::msg::Bool>("/set_initialpose", 5,setpose_Callback);` |

Configuration files: [config/multi.yaml](config/multi.yaml), [param/mux.yaml](param/mux.yaml).

Remaining original absolute-path references (review/override or edit a local configuration before use): `scripts/leadercar.sh:4`, `scripts/slavecar.sh:4`. Paths are retained where changing them could alter application behavior; no workstation layout is promised.

Sample maps, calibration, frames, gains, battery thresholds and sensor values are source examples. They have not been tuned for another chassis. Runtime prompts and interface string values retain their original language where translation would change behavior.

## Maintenance and usage

Maintained by LucSys Robotics. See [NOTICE.md](NOTICE.md), the [Software Usage policy](../../../SOFTWARE_USE_POLICY.md) and [technical changes](../../Guides/Preparation_Changes.md). Original third-party licenses and attribution remain applicable. Source availability does not establish hardware compatibility, safety or preinstallation.
