# Sensor and driver selection

A sensor family name does not select one interchangeable driver. Match the full model, transport, firmware/SDK version, CPU architecture and ROS distribution before installation. The [compatibility matrix](../../Compatibility_and_Support/Compatibility_Matrix.md) does not claim every sensor is installed on every robot.

| Source evidence | Driver/configuration distinction | Integration checks |
|---|---|---|
| LS M10/M10P/N10/N10Plus | UART and network branches; lscx and dual-LiDAR variants | Exact model/port or IP; scan frame and timing |
| LD STL19P/STL06NBJ/STL19N | Model-specific launch/configuration | Serial transport and packet support |
| RPLIDAR C1 | `rplidar_c1` selection in bringup configuration | Driver version/model support; not a generic LS/LD substitute |
| Two LiDARs | `double_lidar_fusion` plus two configured inputs | Unique ports/frames, measured transforms and timing |
| Astra / Dabai / Gemini depth cameras | `astra_camera` model launch files and separately supplied SDKs | Exact camera generation, USB ID, supported SDK and architecture |
| USB RGB camera | `usb_cam` branch, separate from depth cameras | Actual video device, resolution and image topic |
| Radar | `wheeltec_radar` and tracker dependency | Model/transport, detections and coordinate frame |
| GNSS / RTK | NMEA, u-blox and dual-RTK branches | Receiver protocol, antenna/frame geometry, fix quality and time |
| 3D LiDAR / IMU | G70/G90 configurations and LIO-SAM/LeGO-LOAM integrations | Point fields, IMU convention, calibration and synchronization |
| Standalone IMUs | yesense, fdilink and hipnuc source families | Exact device, units, axes and protocol; do not combine with chassis IMU under the same publisher identity |
| Ultrasonic sensors | Optional driver/bringup resources | Hardware interface and actual driver dependency; not included by enabling a label alone |

Radar source also exposes model-specific `radarscan`, `radartrack` and `radarpointcloud` processing and a scan conversion route. Confirm transport and message contract; these are not generic LiDAR outputs. For point-cloud conversion, calibration and diagnostic tools, see [developer resources](../../../02_Applications/Guides/Developer_Tools.md).

## Install and bring up

1. Identify hardware and select its matching release from the manufacturer's official driver, or the lawfully supplied matched workspace. Review the license and dependency manifest first. This update does not redistribute the entire sensor SDK collection.
2. Confirm OS-level access without starting motion nodes. Use the correct serial device, network interface or camera device. Configure permissions for the intended account; do not solve every problem with unrestricted device access.
3. Inspect the selected launch file and parameter file. The `turn_on_wheeltec_robot` bringup selects sensor branches; it is not included by installing the public `lucsys_chassis_driver` alone. Avoid launching a second chassis driver through sensor/application wrappers.
4. Check the actual topics and message types. Reference examples use `/scan`, `/camera/color/image_raw`, `/camera/color/camera_info` and `/camera/depth/image_raw`; a USB camera can use `/image_raw`. These names are configuration-dependent.
5. Set measured transforms and verify timestamps, rates, units and orientation before localization or motion. Do not copy a different vehicle's extrinsics or enable duplicate TF publishers.

Read-only diagnostics in an already configured ROS environment:

```bash
ros2 topic list -t
ros2 topic info /scan --verbose
ros2 topic hz /scan
ros2 topic echo /scan --once
```

These commands inspect the active graph; they do not install or validate a driver. If no data arrives, check power/transport first, then device permission, driver/model selection, topic remapping and QoS. A visible point cloud does not prove correct calibration or safe obstacle detection.

Prefer upstream sources such as [Orbbec](https://github.com/orbbec), [SLAMTEC](https://github.com/Slamtec) and [ROS usb_cam](https://github.com/ros-drivers/usb_cam) after selecting a supported model and version. These organization/project links are discovery references, not pinned replacement dependencies. Mixed ARM32, AArch64, x86-64 and i386 libraries in driver archives must not be installed together blindly. Proprietary SDKs and unresolved binaries remain excluded from this update.
