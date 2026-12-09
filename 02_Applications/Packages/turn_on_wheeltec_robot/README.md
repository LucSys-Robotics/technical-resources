# turn_on_wheeltec_robot

Original Position message, launch/configuration compatibility layer; reuses the existing public LucSys chassis driver and IMU processor.

## Scope and status

ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903. Package version: `0.0.0`. LucSys model mapping: **Unknown** unless the shared compatibility matrix explicitly confirms it.

`SOURCE_AVAILABLE`, `DOCUMENTED`. Static preparation checks are recorded in the shared validation summary. `BUILD_VERIFIED`, `RUNTIME_VERIFIED`, `HARDWARE_VERIFIED`: **not established**. Factory preinstallation: **Unknown**.

No duplicate chassis source or robot model is included. Build lucsys_chassis_driver from the existing chassis-drivers entry. Set start_state_publisher:=false when launching the model-description helper without external URDF; launch an independently matched existing model yourself. Retained static TF values and legacy car_mode names are not LucSys model mappings. Avoid duplicate TF publishers.

## Dependencies and installation

Shared setup: [Quick Start](../../Guides/Quick_Start.md). Select packages for your platform; do not build all platform-specific examples indiscriminately.

Repository-provided dependencies: `double_lidar_fusion`, `lucsys_chassis_driver`, `wheeltec_robot_msg`, `wheeltec_ultrasonic`.

Declared/build/launch dependencies outside this selection: `ackermann_msgs`, `ament_cmake`, `ament_index_cpp`, `ament_index_python`, `ament_lint_auto`, `ament_lint_common`, `astra_camera`, `boost`, `geometry_msgs`, `hipnuc_imu`, `image_transport`, `imu_processors`, `joint_state_publisher`, `launch`, `launch_ros`, `ldlidar`, `lslidar_driver`, `nav2_common`, `nav2_msgs`, `nav_msgs`, `pointcloud_to_laserscan`, `python3-yaml`, `rclcpp`, `rclcpp_action`, `rclpy`, `robot_localization`, `robot_state_publisher`, `rosidl_default_generators`, `rosidl_default_runtime`, `rplidar_ros`, `sensor_msgs`, `serial`, `std_msgs`, `std_srvs`, `tf2`, `tf2_geometry_msgs`, `tf2_ros`, `turtlesim`, `usb_cam`, `wheeltec_robot_urdf`, `yesense_std_ros2`. Launch dependencies include optional sensor/platform branches; choose the branch before installing. Resolve official ROS packages through the matching ROS distribution, and obtain board SDKs from their rights holders.

Additional imported Python modules: `ament_index_python`, `launch`, `launch_ros`, `nav2_common`, `yaml`. Not all Python names are ROS package or pip distribution names; `cv2` is OpenCV, `yaml` is PyYAML, `PIL` is Pillow and `serial` is pyserial. Do not install similarly named unverified packages.

After provisioning the dependencies in a reviewed ROS 2 workspace:

```bash
colcon build --symlink-install --packages-up-to turn_on_wheeltec_robot
source install/setup.bash
```

This is an installation recipe, not a claim that a ROS build was performed locally.

## Entry points

This package supplies launch/configuration, interfaces or plugins; there may be no standalone executable.
- [launch/base_serial.launch.py](launch/base_serial.launch.py) — `ros2 launch turn_on_wheeltec_robot base_serial.launch.py`; inspect its arguments and prerequisites first.
- [launch/wheeltec_lidar.launch.py](launch/wheeltec_lidar.launch.py) — `ros2 launch turn_on_wheeltec_robot wheeltec_lidar.launch.py`; inspect its arguments and prerequisites first.
- [launch/imu_processor.launch.py](launch/imu_processor.launch.py) — `ros2 launch turn_on_wheeltec_robot imu_processor.launch.py`; inspect its arguments and prerequisites first.
- [launch/wheeltec_ekf.launch.py](launch/wheeltec_ekf.launch.py) — `ros2 launch turn_on_wheeltec_robot wheeltec_ekf.launch.py`; inspect its arguments and prerequisites first.
- [launch/wheeltec_sensors.launch.py](launch/wheeltec_sensors.launch.py) — `ros2 launch turn_on_wheeltec_robot wheeltec_sensors.launch.py`; inspect its arguments and prerequisites first.
- [launch/turn_on_wheeltec_robot.launch.py](launch/turn_on_wheeltec_robot.launch.py) — `ros2 launch turn_on_wheeltec_robot turn_on_wheeltec_robot.launch.py`; inspect its arguments and prerequisites first.
- [launch/wheeltec_camera.launch.py](launch/wheeltec_camera.launch.py) — `ros2 launch turn_on_wheeltec_robot wheeltec_camera.launch.py`; inspect its arguments and prerequisites first.
- [launch/robot_mode_description.launch.py](launch/robot_mode_description.launch.py) — `ros2 launch turn_on_wheeltec_robot robot_mode_description.launch.py`; inspect its arguments and prerequisites first.

These commands can start motion, sensors or network clients. First inspect launch choices, command ownership and frames; use controlled testing with the actual robot configuration.

## Interfaces and configuration


Interface definition: [msg/Position.msg](msg/Position.msg).

Configuration files: [config/wheeltec_param_back.yaml](config/wheeltec_param_back.yaml), [config/ekf_carto.yaml](config/ekf_carto.yaml), [config/ekf.yaml](config/ekf.yaml), [config/robot_model.yaml](config/robot_model.yaml), [config/ekf_nav.yaml](config/ekf_nav.yaml), [config/wheeltec_param.yaml](config/wheeltec_param.yaml), [config/camera_info.yaml](config/camera_info.yaml), [config/imu.yaml](config/imu.yaml).

Remaining original absolute-path references (review/override or edit a local configuration before use): `config/ekf_carto.yaml:21`, `config/ekf.yaml:21`, `config/ekf_nav.yaml:21`. Paths are retained where changing them could alter application behavior; no workstation layout is promised.

Sample maps, calibration, frames, gains, battery thresholds and sensor values are source examples. They have not been tuned for another chassis. Runtime prompts and interface string values retain their original language where translation would change behavior.

## Maintenance and usage

Maintained by LucSys Robotics. See [NOTICE.md](NOTICE.md), the [Software Usage policy](../../../SOFTWARE_USE_POLICY.md) and [technical changes](../../Guides/Preparation_Changes.md). Original third-party licenses and attribution remain applicable. Source availability does not establish hardware compatibility, safety or preinstallation.
