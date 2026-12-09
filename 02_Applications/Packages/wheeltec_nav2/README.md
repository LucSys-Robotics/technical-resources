# wheeltec_nav2

Saved-map localization, Nav2 bringup, mapping integration, parameter sets and waypoint/relocalization launch resources.

## Scope and status

ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903. Package version: `0.0.0`. LucSys model mapping: **Unknown** unless the shared compatibility matrix explicitly confirms it.

`SOURCE_AVAILABLE`, `DOCUMENTED`. Static preparation checks are recorded in the shared validation summary. `BUILD_VERIFIED`, `RUNTIME_VERIFIED`, `HARDWARE_VERIFIED`: **not established**. Factory preinstallation: **Unknown**.

Use an exact matched Nav2 release. The inspected Nav2 snapshot reports 1.1.20 and includes a route backport; do not assume stock Humble supplies every configured plugin. Sample maps and parameters are not validated for customer hardware.

## Dependencies and installation

Shared setup: [Quick Start](../../Guides/Quick_Start.md). Select packages for your platform; do not build all platform-specific examples indiscriminately.

Repository-provided dependencies: `auto_relocalization`, `nav2_waypoint_cycle`, `turn_on_wheeltec_robot`, `wheeltec_radar`, `wheeltec_slam_toolbox`.

Declared/build/launch dependencies outside this selection: `ament_cmake`, `ament_index_python`, `ament_lint_auto`, `ament_lint_common`, `launch`, `launch_ros`, `nav2_bringup`, `nav2_common`, `nav2_lifecycle_manager`, `nav2_map_server`, `python3-yaml`, `rclcpp_components`. Launch dependencies include optional sensor/platform branches; choose the branch before installing. Resolve official ROS packages through the matching ROS distribution, and obtain board SDKs from their rights holders.

Additional imported Python modules: `ament_index_python`, `launch`, `launch_ros`, `nav2_common`, `yaml`. Not all Python names are ROS package or pip distribution names; `cv2` is OpenCV, `yaml` is PyYAML, `PIL` is Pillow and `serial` is pyserial. Do not install similarly named unverified packages.

After provisioning the dependencies in a reviewed ROS 2 workspace:

```bash
colcon build --symlink-install --packages-up-to wheeltec_nav2
source install/setup.bash
```

This is an installation recipe, not a claim that a ROS build was performed locally.

## Entry points

This package supplies launch/configuration, interfaces or plugins; there may be no standalone executable.
- [launch/save_map.launch.py](launch/save_map.launch.py) — `ros2 launch wheeltec_nav2 save_map.launch.py`; inspect its arguments and prerequisites first.
- [launch/wheeltec_nav2_model.launch.py](launch/wheeltec_nav2_model.launch.py) — `ros2 launch wheeltec_nav2 wheeltec_nav2_model.launch.py`; inspect its arguments and prerequisites first.
- [launch/bringup_launch.py](launch/bringup_launch.py) — `ros2 launch wheeltec_nav2 bringup_launch.py`; inspect its arguments and prerequisites first.
- [launch/wheeltec_nav2_with_radar.launch.py](launch/wheeltec_nav2_with_radar.launch.py) — `ros2 launch wheeltec_nav2 wheeltec_nav2_with_radar.launch.py`; inspect its arguments and prerequisites first.
- [launch/wheeltec_nav2.launch.py](launch/wheeltec_nav2.launch.py) — `ros2 launch wheeltec_nav2 wheeltec_nav2.launch.py`; inspect its arguments and prerequisites first.
- [launch/slam_launch.py](launch/slam_launch.py) — `ros2 launch wheeltec_nav2 slam_launch.py`; inspect its arguments and prerequisites first.

These commands can start motion, sensors or network clients. First inspect launch choices, command ownership and frames; use controlled testing with the actual robot configuration.

## Interfaces and configuration


Configuration files: [map/WHEELTEC.yaml](map/WHEELTEC.yaml), [param/wheeltec_demo_params/param_mini_4wd_DWB.yaml](param/wheeltec_demo_params/param_mini_4wd_DWB.yaml), [param/wheeltec_demo_params/param_mini_diff_DWB.yaml](param/wheeltec_demo_params/param_mini_diff_DWB.yaml), [param/wheeltec_demo_params/param_mini_mec_DWB.yaml](param/wheeltec_demo_params/param_mini_mec_DWB.yaml), [param/wheeltec_demo_params/param_mini_akm_RPP.yaml](param/wheeltec_demo_params/param_mini_akm_RPP.yaml), [param/wheeltec_params/param_V550_4wd.yaml](param/wheeltec_params/param_V550_4wd.yaml), [param/wheeltec_params/wheeltec_mec_mppi_demo.yaml](param/wheeltec_params/wheeltec_mec_mppi_demo.yaml), [param/wheeltec_params/param_S300_mini.yaml](param/wheeltec_params/param_S300_mini.yaml), [param/wheeltec_params/param_flagship_four_wheel_diff_dl.yaml](param/wheeltec_params/param_flagship_four_wheel_diff_dl.yaml), [param/wheeltec_params/param_senior_mec_bs.yaml](param/wheeltec_params/param_senior_mec_bs.yaml), [param/wheeltec_params/param_four_wheel_diff_dl.yaml](param/wheeltec_params/param_four_wheel_diff_dl.yaml), [param/wheeltec_params/param_V550_akm.yaml](param/wheeltec_params/param_V550_akm.yaml), [param/wheeltec_params/param_mini_omni.yaml](param/wheeltec_params/param_mini_omni.yaml), [param/wheeltec_params/param_V550_mec.yaml](param/wheeltec_params/param_V550_mec.yaml), [param/wheeltec_params/param_senior_akm.yaml](param/wheeltec_params/param_senior_akm.yaml), [param/wheeltec_params/param_mini_diff.yaml](param/wheeltec_params/param_mini_diff.yaml), [param/wheeltec_params/param_senior_4wd_bs.yaml](param/wheeltec_params/param_senior_4wd_bs.yaml), [param/wheeltec_params/param_S300_pro.yaml](param/wheeltec_params/param_S300_pro.yaml), [param/wheeltec_params/param_top_omni.yaml](param/wheeltec_params/param_top_omni.yaml), [param/wheeltec_params/param_senior_4wd_dl.yaml](param/wheeltec_params/param_senior_4wd_dl.yaml), [param/wheeltec_params/param_autoware_top_akm_dual_antenna.yaml](param/wheeltec_params/param_autoware_top_akm_dual_antenna.yaml), [param/wheeltec_params/param_mini_tank.yaml](param/wheeltec_params/param_mini_tank.yaml), [param/wheeltec_params/wheeltec_diff_mppi_demo.yaml](param/wheeltec_params/wheeltec_diff_mppi_demo.yaml), [param/wheeltec_params/param_flagship_four_wheel_diff_bs.yaml](param/wheeltec_params/param_flagship_four_wheel_diff_bs.yaml), [param/wheeltec_params/param_autoware_top_akm_single_antenna.yaml](param/wheeltec_params/param_autoware_top_akm_single_antenna.yaml), [param/wheeltec_params/param_four_wheel_diff_bs.yaml](param/wheeltec_params/param_four_wheel_diff_bs.yaml), [param/wheeltec_params/param_senior_mec_dl.yaml](param/wheeltec_params/param_senior_mec_dl.yaml), [param/wheeltec_params/param_senior_diff.yaml](param/wheeltec_params/param_senior_diff.yaml), [param/wheeltec_params/param_top_akm_bs.yaml](param/wheeltec_params/param_top_akm_bs.yaml), [param/wheeltec_params/param_flagship_4wd_bs.yaml](param/wheeltec_params/param_flagship_4wd_bs.yaml), [param/wheeltec_params/param_R550A_PLUS_mec_arm.yaml](param/wheeltec_params/param_R550A_PLUS_mec_arm.yaml), [param/wheeltec_params/param_top_mec_bs.yaml](param/wheeltec_params/param_top_mec_bs.yaml), [param/wheeltec_params/param_flagship_mec_bs.yaml](param/wheeltec_params/param_flagship_mec_bs.yaml), [param/wheeltec_params/param_top_4wd_bs.yaml](param/wheeltec_params/param_top_4wd_bs.yaml), [param/wheeltec_params/param_S200_4wd.yaml](param/wheeltec_params/param_S200_4wd.yaml), [param/wheeltec_params/param_senior_omni.yaml](param/wheeltec_params/param_senior_omni.yaml), [param/wheeltec_params/param_top_mec_EightDrive.yaml](param/wheeltec_params/param_top_mec_EightDrive.yaml), [param/wheeltec_params/param_flagship_mec_dl.yaml](param/wheeltec_params/param_flagship_mec_dl.yaml), [param/wheeltec_params/param_top_4wd_dl.yaml](param/wheeltec_params/param_top_4wd_dl.yaml), [param/wheeltec_params/param_mini_akm.yaml](param/wheeltec_params/param_mini_akm.yaml), [param/wheeltec_params/param_senior_mec_EightDrive.yaml](param/wheeltec_params/param_senior_mec_EightDrive.yaml), [param/wheeltec_params/param_mini_4wd.yaml](param/wheeltec_params/param_mini_4wd.yaml), [param/wheeltec_params/param_V650_diff.yaml](param/wheeltec_params/param_V650_diff.yaml), [param/wheeltec_params/param_autoware_senior_akm.yaml](param/wheeltec_params/param_autoware_senior_akm.yaml), [param/wheeltec_params/param_top_akm_dl.yaml](param/wheeltec_params/param_top_akm_dl.yaml), [param/wheeltec_params/param_R550A_PLUS_4wd_arm.yaml](param/wheeltec_params/param_R550A_PLUS_4wd_arm.yaml), [param/wheeltec_params/param_mini_mec.yaml](param/wheeltec_params/param_mini_mec.yaml), [param/wheeltec_params/param_flagship_4wd_dl.yaml](param/wheeltec_params/param_flagship_4wd_dl.yaml), [param/wheeltec_params/param_top_mec_dl.yaml](param/wheeltec_params/param_top_mec_dl.yaml), [param/wheeltec_params/param_S100_diff.yaml](param/wheeltec_params/param_S100_diff.yaml).

Remaining original absolute-path references (review/override or edit a local configuration before use): `launch/save_map.launch.py:30`, `launch/save_map.launch.py:41`, `launch/save_map.launch.py:51`, `launch/save_map.launch.py:63`. Paths are retained where changing them could alter application behavior; no workstation layout is promised.

Sample maps, calibration, frames, gains, battery thresholds and sensor values are source examples. They have not been tuned for another chassis. Runtime prompts and interface string values retain their original language where translation would change behavior.

## Maintenance and usage

Maintained by LucSys Robotics. See [NOTICE.md](NOTICE.md), the [Software Usage policy](../../../SOFTWARE_USE_POLICY.md) and [technical changes](../../Guides/Preparation_Changes.md). Original third-party licenses and attribution remain applicable. Source availability does not establish hardware compatibility, safety or preinstallation.
