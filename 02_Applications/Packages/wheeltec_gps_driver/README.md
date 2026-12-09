# wheeltec_gps_driver

NMEA/u-blox/dual-RTK launch integration, GPS path display and mapviz configuration.

## Scope and status

ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903. Package version: `0.0.0`. LucSys model mapping: **Unknown** unless the shared compatibility matrix explicitly confirms it.

`SOURCE_AVAILABLE`, `DOCUMENTED`. Static preparation checks are recorded in the shared validation summary. `BUILD_VERIFIED`, `RUNTIME_VERIFIED`, `HARDWARE_VERIFIED`: **not established**. Factory preinstallation: **Unknown**.

External nmea_navsat_driver/ublox/mapviz/swri packages must match the selected receiver branch. Sample geographic origins are examples, not customer deployment coordinates.

## Dependencies and installation

Shared setup: [Quick Start](../../Guides/Quick_Start.md). Select packages for your platform; do not build all platform-specific examples indiscriminately.

Repository-provided dependencies: `wheeltec_dual_rtk_driver`.

Declared/build/launch dependencies outside this selection: `ament_cmake`, `ament_index_python`, `ament_lint_auto`, `ament_lint_common`, `geometry_msgs`, `launch`, `launch_ros`, `mapviz`, `nav2_msgs`, `nmea_navsat_driver`, `rclcpp`, `rclpy`, `sensor_msgs`, `swri_transform_util`, `tf2_geometry_msgs`, `tf2_ros`, `ublox_gps`. Launch dependencies include optional sensor/platform branches; choose the branch before installing. Resolve official ROS packages through the matching ROS distribution, and obtain board SDKs from their rights holders.

Additional imported Python modules: `ament_index_python`, `launch`, `launch_ros`. Not all Python names are ROS package or pip distribution names; `cv2` is OpenCV, `yaml` is PyYAML, `PIL` is Pillow and `serial` is pyserial. Do not install similarly named unverified packages.

After provisioning the dependencies in a reviewed ROS 2 workspace:

```bash
colcon build --symlink-install --packages-up-to wheeltec_gps_driver
source install/setup.bash
```

This is an installation recipe, not a claim that a ROS build was performed locally.

## Entry points

- `ros2 run wheeltec_gps_driver gps_path`
- [launch/wheeltec_dual_rtk_driver_unicore.launch.py](launch/wheeltec_dual_rtk_driver_unicore.launch.py) — `ros2 launch wheeltec_gps_driver wheeltec_dual_rtk_driver_unicore.launch.py`; inspect its arguments and prerequisites first.
- [launch/wheeltec_nmea_driver.launch.py](launch/wheeltec_nmea_driver.launch.py) — `ros2 launch wheeltec_gps_driver wheeltec_nmea_driver.launch.py`; inspect its arguments and prerequisites first.
- [launch/wheeltec_ublox_driver.launch.py](launch/wheeltec_ublox_driver.launch.py) — `ros2 launch wheeltec_gps_driver wheeltec_ublox_driver.launch.py`; inspect its arguments and prerequisites first.
- [launch/ublox_gps_path.launch.py](launch/ublox_gps_path.launch.py) — `ros2 launch wheeltec_gps_driver ublox_gps_path.launch.py`; inspect its arguments and prerequisites first.
- [launch/nmea_gps_path.launch.py](launch/nmea_gps_path.launch.py) — `ros2 launch wheeltec_gps_driver nmea_gps_path.launch.py`; inspect its arguments and prerequisites first.
- [launch/mapviz.launch.py](launch/mapviz.launch.py) — `ros2 launch wheeltec_gps_driver mapviz.launch.py`; inspect its arguments and prerequisites first.
- [launch/nmea_gps_path_dualrtk.launch.py](launch/nmea_gps_path_dualrtk.launch.py) — `ros2 launch wheeltec_gps_driver nmea_gps_path_dualrtk.launch.py`; inspect its arguments and prerequisites first.
- [launch/wheeltec_dual_rtk_driver_nmea.launch.py](launch/wheeltec_dual_rtk_driver_nmea.launch.py) — `ros2 launch wheeltec_gps_driver wheeltec_dual_rtk_driver_nmea.launch.py`; inspect its arguments and prerequisites first.
- [launch/unicore_gps_path_dualrtk.launch.py](launch/unicore_gps_path_dualrtk.launch.py) — `ros2 launch wheeltec_gps_driver unicore_gps_path_dualrtk.launch.py`; inspect its arguments and prerequisites first.

These commands can start motion, sensors or network clients. First inspect launch choices, command ownership and frames; use controlled testing with the actual robot configuration.

## Interfaces and configuration

The following table traces endpoint construction to the retained source. Expressions are literal source expressions, including dynamically configured names; it is not a runtime-discovered topic list.

| Source | Endpoint construction |
|---|---|
| [src/gps_path.cpp:23](src/gps_path.cpp#L23) | `C++ endpoint: state_pub_ = create_publisher<nav_msgs::msg::Path>("gps_path", 10);` |
| [src/gps_path.cpp:24](src/gps_path.cpp#L24) | `C++ endpoint: subscription_ = this->create_subscription<sensor_msgs::msg::NavSatFix>(` |

Configuration files: [config/nmea_serial_driver.yaml](config/nmea_serial_driver.yaml), [config/ublox_serial_driver.yaml](config/ublox_serial_driver.yaml), [config/wheeltec_dual_rtk_nmea_serial_driver.yaml](config/wheeltec_dual_rtk_nmea_serial_driver.yaml).

Sample maps, calibration, frames, gains, battery thresholds and sensor values are source examples. They have not been tuned for another chassis. Runtime prompts and interface string values retain their original language where translation would change behavior.

## Maintenance and usage

Maintained by LucSys Robotics. See [NOTICE.md](NOTICE.md), the [Software Usage policy](../../../SOFTWARE_USE_POLICY.md) and [technical changes](../../Guides/Preparation_Changes.md). Original third-party licenses and attribution remain applicable. Source availability does not establish hardware compatibility, safety or preinstallation.
