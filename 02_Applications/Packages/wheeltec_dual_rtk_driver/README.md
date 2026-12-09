# wheeltec_dual_rtk_driver

Serial dual-RTK parsing and publication with coordinate/heading conversion.

## Scope and status

ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903. Package version: `0.0.0`. LucSys model mapping: **Unknown** unless the shared compatibility matrix explicitly confirms it.

`SOURCE_AVAILABLE`, `DOCUMENTED`. Static preparation checks are recorded in the shared validation summary. `BUILD_VERIFIED`, `RUNTIME_VERIFIED`, `HARDWARE_VERIFIED`: **not established**. Factory preinstallation: **Unknown**.

Requires the matching receiver protocol, serial permissions, pyserial and pyproj. Antenna baseline and coordinate reference must match the actual installation.

## Dependencies and installation

Shared setup: [Quick Start](../../Guides/Quick_Start.md). Select packages for your platform; do not build all platform-specific examples indiscriminately.

Repository-provided dependencies: None identified directly.

Declared/build/launch dependencies outside this selection: `ament_copyright`, `ament_flake8`, `ament_index_python`, `ament_pep257`, `geometry_msgs`, `launch`, `launch_ros`, `nav_msgs`, `python3-pyproj`, `python3-pytest`, `python3-serial`, `rclpy`, `sensor_msgs`, `tf_transformations`. Launch dependencies include optional sensor/platform branches; choose the branch before installing. Resolve official ROS packages through the matching ROS distribution, and obtain board SDKs from their rights holders.

Additional imported Python modules: `ament_index_python`, `geometry_msgs`, `launch`, `launch_ros`, `nav_msgs`, `pyproj`, `rclpy`, `sensor_msgs`, `serial`, `tf_transformations`. Not all Python names are ROS package or pip distribution names; `cv2` is OpenCV, `yaml` is PyYAML, `PIL` is Pillow and `serial` is pyserial. Do not install similarly named unverified packages.

After provisioning the dependencies in a reviewed ROS 2 workspace:

```bash
colcon build --symlink-install --packages-up-to wheeltec_dual_rtk_driver
source install/setup.bash
```

This is an installation recipe, not a claim that a ROS build was performed locally.

## Entry points

- `ros2 run wheeltec_dual_rtk_driver dual_rtk_driver_node` — `wheeltec_dual_rtk_driver.wheeltec_dual_rtk_driver:main`
- `ros2 run wheeltec_dual_rtk_driver serial_demo_node` — `wheeltec_dual_rtk_driver.serial_demo:main`
- [launch/wheeltec_dual_rtk_driver_unicore.launch.py](launch/wheeltec_dual_rtk_driver_unicore.launch.py) — `ros2 launch wheeltec_dual_rtk_driver wheeltec_dual_rtk_driver_unicore.launch.py`; inspect its arguments and prerequisites first.

These commands can start motion, sensors or network clients. First inspect launch choices, command ownership and frames; use controlled testing with the actual robot configuration.

## Interfaces and configuration

The following table traces endpoint construction to the retained source. Expressions are literal source expressions, including dynamically configured names; it is not a runtime-discovered topic list.

| Source | Endpoint construction |
|---|---|
| [wheeltec_dual_rtk_driver/wheeltec_dual_rtk_driver.py:51](wheeltec_dual_rtk_driver/wheeltec_dual_rtk_driver.py#L51) | `create_publisher: NavSatFix, '/gps/fix', 10` |
| [wheeltec_dual_rtk_driver/wheeltec_dual_rtk_driver.py:52](wheeltec_dual_rtk_driver/wheeltec_dual_rtk_driver.py#L52) | `create_publisher: Odometry, '/gps/utm_pose', 10` |
| [wheeltec_dual_rtk_driver/wheeltec_dual_rtk_driver.py:53](wheeltec_dual_rtk_driver/wheeltec_dual_rtk_driver.py#L53) | `create_publisher: Vector3Stamped, '/gps/euler', 10` |

Sample maps, calibration, frames, gains, battery thresholds and sensor values are source examples. They have not been tuned for another chassis. Runtime prompts and interface string values retain their original language where translation would change behavior.

## Maintenance and usage

Maintained by LucSys Robotics. See [NOTICE.md](NOTICE.md), the [Software Usage policy](../../../SOFTWARE_USE_POLICY.md) and [technical changes](../../Guides/Preparation_Changes.md). Original third-party licenses and attribution remain applicable. Source availability does not establish hardware compatibility, safety or preinstallation.
