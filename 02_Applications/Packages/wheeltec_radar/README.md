# wheeltec_radar

Serial/network radar nodes and conversion helpers for radar-assisted tracking.

## Scope and status

ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903. Package version: `0.0.0`. LucSys model mapping: **Unknown** unless the shared compatibility matrix explicitly confirms it.

`SOURCE_AVAILABLE`, `DOCUMENTED`. Static preparation checks are recorded in the shared validation summary. `BUILD_VERIFIED`, `RUNTIME_VERIFIED`, `HARDWARE_VERIFIED`: **not established**. Factory preinstallation: **Unknown**.

Requires the exact radar protocol, radar_msgs, serial and PCL dependencies. No generic radar compatibility is asserted.

## Dependencies and installation

Shared setup: [Quick Start](../../Guides/Quick_Start.md). Select packages for your platform; do not build all platform-specific examples indiscriminately.

Repository-provided dependencies: None identified directly.

Declared/build/launch dependencies outside this selection: `ament_cmake`, `ament_index_cpp`, `ament_index_python`, `ament_lint_auto`, `ament_lint_common`, `launch`, `launch_ros`, `pcl_conversions`, `pcl_ros`, `radar_msgs`, `rclcpp`, `rclcpp_action`, `rclpy`, `rosidl_default_generators`, `rosidl_default_runtime`, `sensor_msgs`, `serial`, `std_msgs`, `std_srvs`, `tf2_ros`. Launch dependencies include optional sensor/platform branches; choose the branch before installing. Resolve official ROS packages through the matching ROS distribution, and obtain board SDKs from their rights holders.

Additional imported Python modules: `ament_index_python`, `launch`, `launch_ros`, `radar_msgs`, `rclpy`, `sensor_msgs`. Not all Python names are ROS package or pip distribution names; `cv2` is OpenCV, `yaml` is PyYAML, `PIL` is Pillow and `serial` is pyserial. Do not install similarly named unverified packages.

After provisioning the dependencies in a reviewed ROS 2 workspace:

```bash
colcon build --symlink-install --packages-up-to wheeltec_radar
source install/setup.bash
```

This is an installation recipe, not a claim that a ROS build was performed locally.

## Entry points

- `ros2 run wheeltec_radar wheeltec_radar_node`
- `ros2 run wheeltec_radar wheeltec_radar_net_node`
- [launch/wheeltec_radar.launch.py](launch/wheeltec_radar.launch.py) — `ros2 launch wheeltec_radar wheeltec_radar.launch.py`; inspect its arguments and prerequisites first.
- [launch/wheeltec_radar_net.launch.py](launch/wheeltec_radar_net.launch.py) — `ros2 launch wheeltec_radar wheeltec_radar_net.launch.py`; inspect its arguments and prerequisites first.

These commands can start motion, sensors or network clients. First inspect launch choices, command ownership and frames; use controlled testing with the actual robot configuration.

## Interfaces and configuration

The following table traces endpoint construction to the retained source. Expressions are literal source expressions, including dynamically configured names; it is not a runtime-discovered topic list.

| Source | Endpoint construction |
|---|---|
| [scripts/transform_scan.py:16](scripts/transform_scan.py#L16) | `create_subscription: RadarScan, '/radarscan', self.listener_callback` |
| [scripts/transform_scan.py:19](scripts/transform_scan.py#L19) | `create_publisher: LaserScan, '/scan2', 10` |
| [src/wheeltec_radar.cpp:141](src/wheeltec_radar.cpp#L141) | `C++ endpoint: pos_Pub = create_publisher<radar_msgs::msg::RadarScan>("/radarscan", 10);` |
| [src/wheeltec_radar.cpp:142](src/wheeltec_radar.cpp#L142) | `C++ endpoint: track_Pub = create_publisher<radar_msgs::msg::RadarTracks>("/radartrack", 10);` |
| [src/wheeltec_radar.cpp:143](src/wheeltec_radar.cpp#L143) | `C++ endpoint: pub_pointcloud_ = create_publisher<PointCloud2>("/radarpointcloud", 10);` |
| [src/wheeltec_radar_net.cpp:243](src/wheeltec_radar_net.cpp#L243) | `C++ endpoint: pos_Pub = create_publisher<radar_msgs::msg::RadarScan>("/radarscan", 10);` |
| [src/wheeltec_radar_net.cpp:244](src/wheeltec_radar_net.cpp#L244) | `C++ endpoint: track_Pub = create_publisher<radar_msgs::msg::RadarTracks>("/radartrack", 10);` |
| [src/wheeltec_radar_net.cpp:245](src/wheeltec_radar_net.cpp#L245) | `C++ endpoint: pub_pointcloud_ = create_publisher<PointCloud2>("/radarpointcloud", 10);` |

Sample maps, calibration, frames, gains, battery thresholds and sensor values are source examples. They have not been tuned for another chassis. Runtime prompts and interface string values retain their original language where translation would change behavior.

## Maintenance and usage

Maintained by LucSys Robotics. See [NOTICE.md](NOTICE.md), the [Software Usage policy](../../../SOFTWARE_USE_POLICY.md) and [technical changes](../../Guides/Preparation_Changes.md). Original third-party licenses and attribution remain applicable. Source availability does not establish hardware compatibility, safety or preinstallation.
