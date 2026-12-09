# Development, calibration and visualization resources

Development tools extend beyond motion applications. This guide records their roles without presenting an entire platform workspace as a public SDK. Existing [model packages](../../03_Shared_Resources/URDF_and_Mesh/README.md), [controller CAD](../../03_Shared_Resources/CAD/controllers/README.md), [electrical references](../../03_Shared_Resources/Electrical/controllers/README.md) and [communication documentation](../../03_Shared_Resources/Compatibility_and_Support/Control_and_Feedback_Interfaces.md) remain the maintained download paths.

| Resource family found in the inputs | Development use | Boundary and preparation decision |
|---|---|---|
| `camera_lidar_calibrator`, `multi_lidar_calibrator` | Camera/LiDAR or multi-LiDAR extrinsic calibration | Exact sensor observations, frames and supported version needed; retain upstream/legacy reference rather than distribute unverified results |
| `imu_utils`, `code_utils` | IMU characterization and related tooling | A tool's presence is not a measured noise model for your IMU |
| `pointcloud_to_laserscan`, `double_lidar_fusion` | Point-cloud projection / dual-scan integration | Height/filter/frame/time assumptions must match sensors; not interchangeable with a native calibrated scan |
| RViz, `tf2_tools`, URDF/mesh display | Inspect frames, geometry and observations | Display success does not establish collision geometry accuracy or dynamics |
| `web_video_server`, QT/video utilities | Viewing image streams and operator interfaces | Network access/privacy/configuration require review; no new exposed service is deployed |
| rosbag and dataset tooling | Repeatable software inputs and diagnostic recordings | Retain timestamps/configuration; recordings may contain site imagery or personal information |
| Gazebo, CARLA, LGSVL and KITTI-related resources | Simulation, datasets and integration experiments | Version/model/data licensing and sensor conventions are separate; no simulator test was performed here |
| Network bridges and platform scripts | Transport/host integration | Review credentials, process-kill commands and platform assumptions before use; not part of the source release |
| Orin GPIO/DTB, compute schematics, BOM/STEP and hub designs | Board-level development | Exact module/carrier/revision only; use manufacturer's current authorized source, not generic robot compatibility |

Before calibration, identify the exact input data and tool version, establish units/frame conventions, then retain the generated result with its hardware IDs and date. Do not overwrite a delivered calibration with example numbers. Check the result against independent observations before any consuming controller is enabled.

For a diagnostic recording, capture only the needed topics in an isolated or authorized environment. Remove credentials and private site data before sharing. A recording can support a reproducible software test, but cannot verify physical emergency-stop, charging contacts or power isolation.

These tools are documented as inspected resources with no new build/runtime/hardware claims. Source rights and complete dependencies must be checked before selecting an upstream release. Legacy ROS tool packages are not silently ported into Humble.

## Included source entry points

[wheeltec_rviz2](../Packages/wheeltec_rviz2/README.md), [wheeltec_joy](../Packages/wheeltec_joy/README.md), [wheeltec_robot_keyboard](../Packages/wheeltec_robot_keyboard/README.md). See each package for exact environment, dependencies and unverified deployment conditions.
