# Mapping, localization and navigation

This guide covers the Humble Orin source snapshot (20260903), its package manifests, launch files and configuration. The [source catalog](../README.md) now provides the application packages under the Software Usage policy. Install matched upstream mapping/navigation dependencies separately. These application workflows are not runtime- or hardware-verified.

## Choose the task

SLAM creates/updates a map; saved-map localization estimates pose in a fixed map; navigation adds planning/control. A successful mapping demonstration does not verify goal navigation, recovery, docking or collision safety. Use the exact sensor, kinematics and parameter file for the delivered robot.

| Task | Inspected package / entry | Dependencies and boundary |
|---|---|---|
| Cartographer mapping/localization | `wheeltec_cartographer`: `cartographer.launch.py`, `cartographer_localization.launch.py` | Vendor bringup, scan/IMU/TF and configuration; 2D vs 3D routes differ |
| slam_toolbox mapping | `wheeltec_slam_toolbox`: `online_sync.launch.py` | Starts chassis/LiDAR; upstream synchronous node; odometry remapped to `odom_combined` |
| GMapping | `slam_gmapping`, `openslam_gmapping` | Supplied manifests declare CC BY-NC-SA 2.0; no blanket commercial reuse or new redistribution here |
| Saved-map navigation | Directory `wheeltec_robot_nav2`, package **`wheeltec_nav2`**, `wheeltec_nav2.launch.py` | Nav2, `nav2_waypoint_cycle`, shared bringup, map and `param_<car_mode>.yaml` |
| Map saving | `wheeltec_nav2`: `save_map.launch.py` | Preserve YAML/image pair and actual output location |
| Exploration | `wheeltec_robot_rrt`: `rrt_exploration.launch.py`, `wheeltec_rrt_slam.launch.py` | Custom `wheeltec_rrt_msg`, action servers and map/navigation integration |
| RGB-D/3D | `slam_rtabmap.launch.py`, `carto_3d.launch.py`, LIO-SAM and LeGO-LOAM integrations | Actual RGB-D or 3D LiDAR/IMU, measured calibration and supported point format |

ORB-SLAM2 and visual vocabulary resources are also additional integration options. Their camera calibration, vocabulary/library dependencies and architecture must be matched independently; their existence does not establish a complete Humble installation.

Nav2 sources include DWB, SMAC, Theta*, MPPI, Pure Pursuit, smoothing, behavior trees, velocity/collision monitoring, waypoint following and routing. A plugin being present in the archive does not mean it is selected in the active parameter file or launch. Inspect the exact plugin IDs and configuration before changing a controller. Software collision monitoring is not a certified physical emergency stop.

## Existing matched workspace workflow

Only after lawful installation of the complete matching workspace, inspect its launch/configuration and confirm sensor/TF inputs. For the inspected navigation wrapper, the actual command is:

```bash
ros2 launch wheeltec_nav2 wheeltec_nav2.launch.py map:=/absolute/path/to/map.yaml
```

**Not tested here.** Replace the path with a real map and matching image. This wrapper starts the chassis bringup, LiDAR and waypoint node; do not run it beside another chassis driver. Its `params` launch argument selects a parameter file, while its default is derived from `car_mode` configuration. Do not select a similarly named vehicle as a substitute for measured geometry and limits.

In a safely configured test environment, verify the map loads at the expected resolution/origin, the robot pose agrees with observations, frames remain consistent and localization is stable before sending any goal. Validate a short clear-space goal with a physical stop and supervised commissioning. Record recovery behavior separately; no automatic safety conclusion follows from a completed goal.

## Relocalization and limits

The optional wrapper dependency `auto_relocalization` is available [separately here](../Packages/auto_relocalization/README.md). Its default map path is not automatically the navigation wrapper's `map` argument. Explicitly match the map configuration before use. It estimates an initial pose and can publish a low-confidence result; it does not certify localization success.

If navigation starts but fails, check missing vendor dependencies, selected parameter file, map path/image, sensor frames, odometry source and duplicate command publishers before changing control gains. If 3D mapping drifts, establish time synchronization and extrinsic calibration first. Upstream [Navigation2](https://github.com/ros-navigation/navigation2), [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox) and [RTAB-Map ROS](https://github.com/introlab/rtabmap_ros) are separate resources; choose an appropriate version and license, not an assumed drop-in replacement for vendor wrappers.

## Included source entry points

[wheeltec_nav2](../Packages/wheeltec_nav2/README.md), [wheeltec_cartographer](../Packages/wheeltec_cartographer/README.md), [wheeltec_slam_toolbox](../Packages/wheeltec_slam_toolbox/README.md), [wheeltec_robot_rtab](../Packages/wheeltec_robot_rtab/README.md), [wheeltec_robot_rrt](../Packages/wheeltec_robot_rrt/README.md), [nav2_custom_behaviors](../Packages/nav2_custom_behaviors/README.md), [nav2_waypoint_cycle](../Packages/nav2_waypoint_cycle/README.md). See each package for exact environment, dependencies and unverified deployment conditions.
