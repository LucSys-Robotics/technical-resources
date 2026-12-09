# Paths, GNSS and multi-robot development

The [catalog](../README.md) provides the inspected Humble path, road-network, GNSS and formation packages. Commands below require their external dependencies and a matched workspace; they were not run on a robot here.

## Recorded paths

`wheeltec_path_follow` provides `save_path.launch.py` and `follow_path.launch.py`. Both declare `pathfilename`; the supplied default is a machine-specific absolute path. Use an explicit existing writable location when recording and the resulting actual file when following. Preserve its format.

```bash
ros2 launch wheeltec_path_follow save_path.launch.py pathfilename:=/absolute/path/to/recorded_path
```

This records in an already commissioned environment; do not launch motion merely to test a path name. The following launch starts `follow_path.py`; with `avoid=False` it also starts `pure_pursuit` and `simple_follower_ros2/lasertracker`. The default `avoid=True` follows a different avoidance/navigation route. Removing the follower package would break the non-avoidance branch. Check both code and launch: `run_in_loop` has a different Python default from the launch's `False`, so the effective configuration depends on the entry used.

Observed interfaces include `/odom_combined`, `/waypoints`, `cmd_vel`, `arrival`, `followpath` and `object_tracker/current_position`. Check actual message types in the installed package. Record the coordinate frame and odometry origin with the path. A recorded trajectory is not automatically portable to another map, wheel calibration or robot. Validate stop/avoidance and completion separately with supervised, matched hardware; do not alter speed/control defaults during documentation cleanup.

## Road-network planning

[road_network_planner](../Packages/road_network_planner/README.md) now includes the original graph/editor, launch and map/config resources. The Software Usage policy applies to covered portions. Independent packaging fixes install the Python module/maps, declare missing dependencies and replace a nonexistent default path with a configurable writable location. Static installation checks passed; no ROS build is claimed.

## GNSS / RTK

The source contains `wheeltec_gps_driver`, `nmea_navsat_driver`, u-blox and dual-RTK integrations. Select by receiver/protocol and antenna layout, not by the word GPS. Confirm fix quality, time, coordinate frame and transform geometry before navigation. Sample origin coordinates are not the customer's location.

The missing comma in `wheeltec_gps_driver/launch/mapviz.launch.py` is repaired in the included reference package, and its declared dependencies were reviewed. The independent syntax patch remains available for review; it does not establish receiver behavior or hardware compatibility. Use the exact receiver's official documentation for configuration.

## Multi-robot operation

`wheeltec_multi/launch/navigation.launch.py` starts navigation and the leader's transform/odometry sender; `wheeltec_slave.launch.py` includes localization, chassis bringup/LiDAR, pose initialization and follower/avoidance components. Preserve namespaces, frame identities, network configuration and the entire dependency chain. A successful ROS discovery test is not formation control validation.

Review network helpers without exposing saved credentials. Establish each robot's independent stop behavior, command ownership and measured frame offsets before coordinated tests. Test communication loss and stale leader data explicitly. Supplied formation offsets, speed limits and obstacle distances are not certified settings for another vehicle, and remain unchanged in this preparation.

## Included source entry points

[wheeltec_path_follow](../Packages/wheeltec_path_follow/README.md), [road_network_planner](../Packages/road_network_planner/README.md), [nav2_gps_waypoint_follower](../Packages/nav2_gps_waypoint_follower/README.md), [wheeltec_gps_driver](../Packages/wheeltec_gps_driver/README.md), [wheeltec_dual_rtk_driver](../Packages/wheeltec_dual_rtk_driver/README.md), [wheeltec_multi](../Packages/wheeltec_multi/README.md). See each package for exact environment, dependencies and unverified deployment conditions.
