# wheeltec_robot_rtab

RTAB-Map RGB-D mapping/localization launch integration.

## Scope and status

ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903. Package version: `0.0.0`. LucSys model mapping: **Unknown** unless the shared compatibility matrix explicitly confirms it.

`SOURCE_AVAILABLE`, `DOCUMENTED`. Static preparation checks are recorded in the shared validation summary. `BUILD_VERIFIED`, `RUNTIME_VERIFIED`, `HARDWARE_VERIFIED`: **not established**. Factory preinstallation: **Unknown**.

Requires matched RTAB-Map components, synchronized RGB/depth/camera-info and calibrated TF. No generic camera support guarantee.

## Dependencies and installation

Shared setup: [Quick Start](../../Guides/Quick_Start.md). Select packages for your platform; do not build all platform-specific examples indiscriminately.

Repository-provided dependencies: `nav2_waypoint_cycle`, `turn_on_wheeltec_robot`, `wheeltec_nav2`.

Declared/build/launch dependencies outside this selection: `ament_cmake`, `ament_index_python`, `ament_lint_auto`, `ament_lint_common`, `depthimage_to_laserscan`, `launch`, `launch_ros`, `launch_xml`, `nav2_bringup`, `python3-yaml`, `rtabmap_odom`, `rtabmap_slam`, `rtabmap_sync`, `tf2_ros`. Launch dependencies include optional sensor/platform branches; choose the branch before installing. Resolve official ROS packages through the matching ROS distribution, and obtain board SDKs from their rights holders.

Additional imported Python modules: `ament_index_python`, `launch`, `launch_ros`, `launch_xml`, `yaml`. Not all Python names are ROS package or pip distribution names; `cv2` is OpenCV, `yaml` is PyYAML, `PIL` is Pillow and `serial` is pyserial. Do not install similarly named unverified packages.

After provisioning the dependencies in a reviewed ROS 2 workspace:

```bash
colcon build --symlink-install --packages-up-to wheeltec_robot_rtab
source install/setup.bash
```

This is an installation recipe, not a claim that a ROS build was performed locally.

## Entry points

This package supplies launch/configuration, interfaces or plugins; there may be no standalone executable.
- [launch/rtabmap.launch.py](launch/rtabmap.launch.py) — `ros2 launch wheeltec_robot_rtab rtabmap.launch.py`; inspect its arguments and prerequisites first.
- [launch/wheeltec_slam_rtab.launch.py](launch/wheeltec_slam_rtab.launch.py) — `ros2 launch wheeltec_robot_rtab wheeltec_slam_rtab.launch.py`; inspect its arguments and prerequisites first.
- [launch/wheeltec_slam_rtab_pure3d.launch.py](launch/wheeltec_slam_rtab_pure3d.launch.py) — `ros2 launch wheeltec_robot_rtab wheeltec_slam_rtab_pure3d.launch.py`; inspect its arguments and prerequisites first.
- [launch/wheeltec_nav2_rtab_pure3d.launch.py](launch/wheeltec_nav2_rtab_pure3d.launch.py) — `ros2 launch wheeltec_robot_rtab wheeltec_nav2_rtab_pure3d.launch.py`; inspect its arguments and prerequisites first.
- [launch/rtabmap_localization.launch.py](launch/rtabmap_localization.launch.py) — `ros2 launch wheeltec_robot_rtab rtabmap_localization.launch.py`; inspect its arguments and prerequisites first.
- [launch/rtabmap_localization_pure3d.launch.py](launch/rtabmap_localization_pure3d.launch.py) — `ros2 launch wheeltec_robot_rtab rtabmap_localization_pure3d.launch.py`; inspect its arguments and prerequisites first.
- [launch/wheeltec_nav2_rtab.launch.py](launch/wheeltec_nav2_rtab.launch.py) — `ros2 launch wheeltec_robot_rtab wheeltec_nav2_rtab.launch.py`; inspect its arguments and prerequisites first.

These commands can start motion, sensors or network clients. First inspect launch choices, command ownership and frames; use controlled testing with the actual robot configuration.

## Interfaces and configuration


Configuration files: [params/rtabmap_nav_params.yaml](params/rtabmap_nav_params.yaml), [params/rtabmap_nav_params_pure3d.yaml](params/rtabmap_nav_params_pure3d.yaml), [params/rtabmap_nav_param_with_scan2.yaml](params/rtabmap_nav_param_with_scan2.yaml), [params/rtab_nav2param_filtered.yaml](params/rtab_nav2param_filtered.yaml).

Sample maps, calibration, frames, gains, battery thresholds and sensor values are source examples. They have not been tuned for another chassis. Runtime prompts and interface string values retain their original language where translation would change behavior.

## Maintenance and usage

Maintained by LucSys Robotics. See [NOTICE.md](NOTICE.md), the [Software Usage policy](../../../SOFTWARE_USE_POLICY.md) and [technical changes](../../Guides/Preparation_Changes.md). Original third-party licenses and attribution remain applicable. Source availability does not establish hardware compatibility, safety or preinstallation.
