# wheeltec_cartographer

Cartographer 2D/3D mapping and asset-writing launch/configuration examples.

## Scope and status

ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903. Package version: `0.0.0`. LucSys model mapping: **Unknown** unless the shared compatibility matrix explicitly confirms it.

`SOURCE_AVAILABLE`, `DOCUMENTED`. Static preparation checks are recorded in the shared validation summary. `BUILD_VERIFIED`, `RUNTIME_VERIFIED`, `HARDWARE_VERIFIED`: **not established**. Factory preinstallation: **Unknown**.

Install matching Cartographer upstream components. Sensor calibration, IMU conventions and sample URDF are specific to the original setup.

## Dependencies and installation

Shared setup: [Quick Start](../../Guides/Quick_Start.md). Select packages for your platform; do not build all platform-specific examples indiscriminately.

Repository-provided dependencies: `turn_on_wheeltec_robot`, `wheeltec_slam_toolbox`.

Declared/build/launch dependencies outside this selection: `ament_cmake`, `ament_index_python`, `ament_lint_auto`, `ament_lint_common`, `cartographer_ros`, `launch`, `launch_ros`, `rtabmap_ros`. Launch dependencies include optional sensor/platform branches; choose the branch before installing. Resolve official ROS packages through the matching ROS distribution, and obtain board SDKs from their rights holders.

Additional imported Python modules: `ament_index_python`, `launch`, `launch_ros`. Not all Python names are ROS package or pip distribution names; `cv2` is OpenCV, `yaml` is PyYAML, `PIL` is Pillow and `serial` is pyserial. Do not install similarly named unverified packages.

After provisioning the dependencies in a reviewed ROS 2 workspace:

```bash
colcon build --symlink-install --packages-up-to wheeltec_cartographer
source install/setup.bash
```

This is an installation recipe, not a claim that a ROS build was performed locally.

## Entry points

This package supplies launch/configuration, interfaces or plugins; there may be no standalone executable.
- [launch/slam_rtabmap.launch.py](launch/slam_rtabmap.launch.py) — `ros2 launch wheeltec_cartographer slam_rtabmap.launch.py`; inspect its arguments and prerequisites first.
- [launch/assets_writer_carto_3d.launch.py](launch/assets_writer_carto_3d.launch.py) — `ros2 launch wheeltec_cartographer assets_writer_carto_3d.launch.py`; inspect its arguments and prerequisites first.
- [launch/cartographer.launch.py](launch/cartographer.launch.py) — `ros2 launch wheeltec_cartographer cartographer.launch.py`; inspect its arguments and prerequisites first.
- [launch/cartographer_localization.launch.py](launch/cartographer_localization.launch.py) — `ros2 launch wheeltec_cartographer cartographer_localization.launch.py`; inspect its arguments and prerequisites first.
- [launch/turtlebot3_scan.launch.py](launch/turtlebot3_scan.launch.py) — `ros2 launch wheeltec_cartographer turtlebot3_scan.launch.py`; inspect its arguments and prerequisites first.
- [launch/carto_3d.launch.py](launch/carto_3d.launch.py) — `ros2 launch wheeltec_cartographer carto_3d.launch.py`; inspect its arguments and prerequisites first.
- [launch/realsense_d400.launch.py](launch/realsense_d400.launch.py) — `ros2 launch wheeltec_cartographer realsense_d400.launch.py`; inspect its arguments and prerequisites first.

These commands can start motion, sensors or network clients. First inspect launch choices, command ownership and frames; use controlled testing with the actual robot configuration.

## Interfaces and configuration


Configuration files: [config/cartographer.lua](config/cartographer.lua), [config/cartographer_lds_2d_localization.lua](config/cartographer_lds_2d_localization.lua), [config/transform.lua](config/transform.lua), [config/carto_3d.lua](config/carto_3d.lua), [config/assets_writer_carto_3d.lua](config/assets_writer_carto_3d.lua).

Remaining original absolute-path references (review/override or edit a local configuration before use): `launch/cartographer_localization.launch.py:25`. Paths are retained where changing them could alter application behavior; no workstation layout is promised.

Sample maps, calibration, frames, gains, battery thresholds and sensor values are source examples. They have not been tuned for another chassis. Runtime prompts and interface string values retain their original language where translation would change behavior.

## Maintenance and usage

Maintained by LucSys Robotics. See [NOTICE.md](NOTICE.md), the [Software Usage policy](../../../SOFTWARE_USE_POLICY.md) and [technical changes](../../Guides/Preparation_Changes.md). Original third-party licenses and attribution remain applicable. Source availability does not establish hardware compatibility, safety or preinstallation.
