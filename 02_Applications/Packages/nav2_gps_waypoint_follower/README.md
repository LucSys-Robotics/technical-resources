# nav2_gps_waypoint_follower

GPS waypoint recording and interactive/logged waypoint navigation, EKF/navsat and mapviz launch examples.

## Scope and status

ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903. Package version: `0.0.0`. LucSys model mapping: **Unknown** unless the shared compatibility matrix explicitly confirms it.

`SOURCE_AVAILABLE`, `DOCUMENTED`. Static preparation checks are recorded in the shared validation summary. `BUILD_VERIFIED`, `RUNTIME_VERIFIED`, `HARDWARE_VERIFIED`: **not established**. Factory preinstallation: **Unknown**.

Requires geographic_msgs, robot_localization and Nav2; RTK/GNSS quality, datum and heading must be validated. Gazebo examples additionally reference ros_gz_sim/nav2_minimal_tb3_sim; availability in the selected Humble environment is Unverified.

## Dependencies and installation

Shared setup: [Quick Start](../../Guides/Quick_Start.md). Select packages for your platform; do not build all platform-specific examples indiscriminately.

Repository-provided dependencies: `nav2_waypoint_cycle`, `turn_on_wheeltec_robot`, `wheeltec_gps_driver`.

Declared/build/launch dependencies outside this selection: `ament_index_python`, `geographic_msgs`, `geometry_msgs`, `launch`, `launch_ros`, `mapviz`, `mapviz_plugins`, `nav2_bringup`, `nav2_common`, `nav2_minimal_tb3_sim`, `nav2_msgs`, `nav2_simple_commander`, `navigation2`, `python3-yaml`, `robot_localization`, `robot_state_publisher`, `ros_gz_sim`, `sensor_msgs`, `swri_transform_util`, `tf2_ros`, `tf_transformations`, `tile_map`. Launch dependencies include optional sensor/platform branches; choose the branch before installing. Resolve official ROS packages through the matching ROS distribution, and obtain board SDKs from their rights holders.

Additional imported Python modules: `ament_index_python`, `geographic_msgs`, `geometry_msgs`, `launch`, `launch_ros`, `nav2_common`, `nav2_msgs`, `nav2_simple_commander`, `rclpy`, `robot_localization`, `sensor_msgs`, `tf_transformations`, `yaml`. Not all Python names are ROS package or pip distribution names; `cv2` is OpenCV, `yaml` is PyYAML, `PIL` is Pillow and `serial` is pyserial. Do not install similarly named unverified packages.

After provisioning the dependencies in a reviewed ROS 2 workspace:

```bash
colcon build --symlink-install --packages-up-to nav2_gps_waypoint_follower
source install/setup.bash
```

This is an installation recipe, not a claim that a ROS build was performed locally.

## Entry points

- `ros2 run nav2_gps_waypoint_follower logged_waypoint_follower` — `nav2_gps_waypoint_follower.logged_waypoint_follower:main`
- `ros2 run nav2_gps_waypoint_follower interactive_waypoint_follower` — `nav2_gps_waypoint_follower.interactive_waypoint_follower:main`
- `ros2 run nav2_gps_waypoint_follower gps_waypoint_logger` — `nav2_gps_waypoint_follower.gps_waypoint_logger:main`
- [launch/dual_ekf_navsat.launch.py](launch/dual_ekf_navsat.launch.py) — `ros2 launch nav2_gps_waypoint_follower dual_ekf_navsat.launch.py`; inspect its arguments and prerequisites first.
- [launch/gps_waypoint_logger.launch.py](launch/gps_waypoint_logger.launch.py) — `ros2 launch nav2_gps_waypoint_follower gps_waypoint_logger.launch.py`; inspect its arguments and prerequisites first.
- [launch/wheeltec_sensors.launch.py](launch/wheeltec_sensors.launch.py) — `ros2 launch nav2_gps_waypoint_follower wheeltec_sensors.launch.py`; inspect its arguments and prerequisites first.
- [launch/mapviz.launch.py](launch/mapviz.launch.py) — `ros2 launch nav2_gps_waypoint_follower mapviz.launch.py`; inspect its arguments and prerequisites first.
- [launch/gps_waypoint_follower.launch.py](launch/gps_waypoint_follower.launch.py) — `ros2 launch nav2_gps_waypoint_follower gps_waypoint_follower.launch.py`; inspect its arguments and prerequisites first.
- [launch/gazebo_gps_world.launch.py](launch/gazebo_gps_world.launch.py) — `ros2 launch nav2_gps_waypoint_follower gazebo_gps_world.launch.py`; inspect its arguments and prerequisites first.

These commands can start motion, sensors or network clients. First inspect launch choices, command ownership and frames; use controlled testing with the actual robot configuration.

## Interfaces and configuration

The following table traces endpoint construction to the retained source. Expressions are literal source expressions, including dynamically configured names; it is not a runtime-discovered topic list.

| Source | Endpoint construction |
|---|---|
| [nav2_gps_waypoint_follower/gps_waypoint_logger.py:39](nav2_gps_waypoint_follower/gps_waypoint_logger.py#L39) | `create_subscription: NavSatFix, '/gps/fix', self.gps_callback` |
| [nav2_gps_waypoint_follower/gps_waypoint_logger.py:42](nav2_gps_waypoint_follower/gps_waypoint_logger.py#L42) | `create_subscription: Imu, '/imu/data_raw', self.imu_callback` |
| [nav2_gps_waypoint_follower/logged_waypoint_follower.py:44](nav2_gps_waypoint_follower/logged_waypoint_follower.py#L44) | `create_client: FromLL, '/fromLL'` |
| [nav2_gps_waypoint_follower/interactive_waypoint_follower.py:18](nav2_gps_waypoint_follower/interactive_waypoint_follower.py#L18) | `create_subscription: PointStamped, '/clicked_point', self.mapviz_wp_cb` |
| [nav2_gps_waypoint_follower/interactive_waypoint_follower.py:21](nav2_gps_waypoint_follower/interactive_waypoint_follower.py#L21) | `create_client: FromLL, '/fromLL'` |

Configuration files: [config/demo_waypoints.yaml](config/demo_waypoints.yaml), [config/nav2_no_map_params.yaml](config/nav2_no_map_params.yaml), [config/dual_ekf_navsat_params.yaml](config/dual_ekf_navsat_params.yaml).

Sample maps, calibration, frames, gains, battery thresholds and sensor values are source examples. They have not been tuned for another chassis. Runtime prompts and interface string values retain their original language where translation would change behavior.

## Maintenance and usage

Maintained by LucSys Robotics. See [NOTICE.md](NOTICE.md), the [Software Usage policy](../../../SOFTWARE_USE_POLICY.md) and [technical changes](../../Guides/Preparation_Changes.md). Original third-party licenses and attribution remain applicable. Source availability does not establish hardware compatibility, safety or preinstallation.
