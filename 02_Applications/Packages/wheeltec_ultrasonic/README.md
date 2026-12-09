# wheeltec_ultrasonic

Ultrasonic enumeration, point-cloud conversion and rear-range ROS nodes.

## Scope and status

ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903. Package version: `0.0.0`. LucSys model mapping: **Unknown** unless the shared compatibility matrix explicitly confirms it.

`SOURCE_AVAILABLE`, `DOCUMENTED`. Static preparation checks are recorded in the shared validation summary. `BUILD_VERIFIED`, `RUNTIME_VERIFIED`, `HARDWARE_VERIFIED`: **not established**. Factory preinstallation: **Unknown**.

Requires matching range topics, sensor placement and controller feedback. Original geometry and parameters remain unverified for other robots.

## Dependencies and installation

Shared setup: [Quick Start](../../Guides/Quick_Start.md). Select packages for your platform; do not build all platform-specific examples indiscriminately.

Repository-provided dependencies: `turn_on_wheeltec_robot`.

Declared/build/launch dependencies outside this selection: `ament_copyright`, `ament_flake8`, `ament_pep257`, `geometry_msgs`, `launch`, `launch_ros`, `message_filters`, `python3-numpy`, `python3-pytest`, `sensor_msgs`, `std_msgs`, `tf2_ros`. Launch dependencies include optional sensor/platform branches; choose the branch before installing. Resolve official ROS packages through the matching ROS distribution, and obtain board SDKs from their rights holders.

Additional imported Python modules: `geometry_msgs`, `launch`, `launch_ros`, `message_filters`, `numpy`, `rclpy`, `sensor_msgs`, `std_msgs`. Not all Python names are ROS package or pip distribution names; `cv2` is OpenCV, `yaml` is PyYAML, `PIL` is Pillow and `serial` is pyserial. Do not install similarly named unverified packages.

After provisioning the dependencies in a reviewed ROS 2 workspace:

```bash
colcon build --symlink-install --packages-up-to wheeltec_ultrasonic
source install/setup.bash
```

This is an installation recipe, not a claim that a ROS build was performed locally.

## Entry points

- `ros2 run wheeltec_ultrasonic ultrasonic_enum_node` — `wheeltec_ultrasonic.ultrasonic_enum:main`
- `ros2 run wheeltec_ultrasonic ultrasonic_points_node` — `wheeltec_ultrasonic.ultrasonic_points:main`
- `ros2 run wheeltec_ultrasonic rear_ultrasonic_node` — `wheeltec_ultrasonic.rear_ultrasonic:main`
- [launch/ultrasonic_pose.launch.py](launch/ultrasonic_pose.launch.py) — `ros2 launch wheeltec_ultrasonic ultrasonic_pose.launch.py`; inspect its arguments and prerequisites first.

These commands can start motion, sensors or network clients. First inspect launch choices, command ownership and frames; use controlled testing with the actual robot configuration.

## Interfaces and configuration

The following table traces endpoint construction to the retained source. Expressions are literal source expressions, including dynamically configured names; it is not a runtime-discovered topic list.

| Source | Endpoint construction |
|---|---|
| [wheeltec_ultrasonic/ultrasonic_enum.py:54](wheeltec_ultrasonic/ultrasonic_enum.py#L54) | `create_publisher: PoseArray, '/ultrasonic/obstacles_pos', 10` |
| [wheeltec_ultrasonic/ultrasonic_enum.py:52](wheeltec_ultrasonic/ultrasonic_enum.py#L52) | `create_subscription: Range, topic, lambda msg, i=idx: self.range_callback(msg, i)` |
| [wheeltec_ultrasonic/rear_ultrasonic.py:36](wheeltec_ultrasonic/rear_ultrasonic.py#L36) | `create_publisher: PoseArray, '/rear_ultrasonic/obstacles_pos', 10` |
| [wheeltec_ultrasonic/rear_ultrasonic.py:34](wheeltec_ultrasonic/rear_ultrasonic.py#L34) | `create_subscription: Range, topic, lambda msg, i=idx: self.range_callback(msg, i)` |
| [wheeltec_ultrasonic/ultrasonic_points.py:68](wheeltec_ultrasonic/ultrasonic_points.py#L68) | `create_subscription: PoseArray, self.input_topic, self.obstacle_callback` |
| [wheeltec_ultrasonic/ultrasonic_points.py:77](wheeltec_ultrasonic/ultrasonic_points.py#L77) | `create_publisher: PointCloud2, self.output_topic, 10` |
| [wheeltec_ultrasonic/ultrasonic_points.py:73](wheeltec_ultrasonic/ultrasonic_points.py#L73) | `create_subscription: PoseArray, '/rear_ultrasonic/obstacles_pos', self.rear_callback` |

Sample maps, calibration, frames, gains, battery thresholds and sensor values are source examples. They have not been tuned for another chassis. Runtime prompts and interface string values retain their original language where translation would change behavior.

## Maintenance and usage

Maintained by LucSys Robotics. See [NOTICE.md](NOTICE.md), the [Software Usage policy](../../../SOFTWARE_USE_POLICY.md) and [technical changes](../../Guides/Preparation_Changes.md). Original third-party licenses and attribution remain applicable. Source availability does not establish hardware compatibility, safety or preinstallation.
