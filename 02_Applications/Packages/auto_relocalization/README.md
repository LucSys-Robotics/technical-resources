# auto_relocalization

A one-shot 2D scan-to-map initial-pose estimator, selected from the 20260903 Humble source snapshot. Original package name/version (`auto_relocalization`, `0.0.0`) and runtime interfaces are retained. [Apache-2.0 LICENSE](LICENSE) and [NOTICE](NOTICE) apply.

Status: **SOURCE_AVAILABLE, DOCUMENTED**. Static syntax, source-equivalence and packaging checks are recorded in [VALIDATION](VALIDATION.md). ROS build, runtime and hardware verification are not claimed. Factory preinstallation: **Unknown**. No chassis/model compatibility is inferred from the package's original Orin workspace.

## Dependencies and installation

Requires a matched ROS 2 Humble environment, `rclpy`, `geometry_msgs`, `sensor_msgs`, `nav_msgs`, launch/ament utilities, NumPy, OpenCV and PyYAML. The original manifest also declares Pillow. Provide a real 2D map YAML/image pair, `sensor_msgs/LaserScan`, and odometry if `use_odom` is enabled. The package does not include a map, LiDAR driver, chassis driver, Nav2 or AMCL.

Copy this directory intact into the `src` directory of a new workspace; do not copy only the Python node. On a prepared Humble machine, from that workspace:

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select auto_relocalization
source install/setup.bash
```

Commands are not tested in a ROS environment during this preparation. Review the resolved dependencies for the target platform. Do not use a system-wide pip upgrade to work around mismatched ROS packages.

## Run with an explicit map

In an isolated test graph or safely restrained setup, with the matching scan and optional odometry available:

```bash
ros2 run auto_relocalization simple_relocalization --ros-args \
  -p map_yaml_path:=/absolute/path/to/map.yaml \
  -p save_debug_image:=false
```

Replace the path with the actual map. The default vendor path is deliberately preserved for source equivalence; it is not a required installation location. Do not run against a live navigation system until the estimate and frame conventions have been validated. This node publishes no velocity, but its output can influence downstream navigation.

The parameter override syntax follows the [ROS 2 Humble node-argument documentation](https://github.com/ros2/ros2_documentation/blob/humble/source/How-To-Guides/Node-arguments.rst).

The supplied `auto_relocalization.launch.py` loads the installed `config/relocalization.yaml`. It does **not** declare a `map_yaml_path` launch argument. Use the `ros2 run ... --ros-args -p` route above for explicit overrides, or deliberately configure the supplied YAML for your installation. Merely appending a guessed launch argument will not fix the default path.

## Interfaces and configuration

| Parameter / interface | Original default or behavior |
|---|---|
| Node | `simple_relocalization` |
| `scan_topic` | `/scan`, `sensor_msgs/LaserScan` |
| `initialpose_topic` | `/initialpose`, `geometry_msgs/PoseWithCovarianceStamped` |
| `use_odom`, `odom_topic` | `True`, `/odom`, `nav_msgs/Odometry` |
| `num_scans` | `1`; optional multi-scan accumulation uses odometry alignment |
| `robot_radius`, `score_threshold`, `high_score` | `0.20`, `0.30`, `0.55`; original algorithm values, not vehicle specifications |
| `top_k`, `coarse_scale`, `coarse_step`, `coarse_yaw_step` | `10`, `4`, `3`, `30` |
| `max_coarse_rays`, `max_fine_rays`, `sigma_px` | `180`, `1000`, `3` |
| `laser_offset_x`, `laser_offset_y` | `0`; requires actual extrinsic assessment |
| `search_x_min/max`, `search_y_min/max` | `-1`; negative bounds are treated as unset by this implementation |
| `known_pose_x/y`, `known_pose_yaw_deg` | `-9999`, `0`; diagnostic/reference settings, not a known robot pose |
| `save_debug_image` | `True`; debug output at `/tmp/relocalization_debug.png` |

The [Python source](auto_relocalization/simple_relocalization.py) and [YAML](config/relocalization.yaml) are the authoritative parameter definitions. No control/algorithm parameters were changed.

## Algorithm and limits

The node loads map image/resolution/origin, creates a distance-transform likelihood field, filters invalid scan ranges, searches coarse positions/headings, refines candidates, and publishes a pose with confidence-dependent covariance. It needs at least 30 usable scan points. Multi-scan mode uses the latest odometry rather than a synchronized scan/odometry stream.

Map pixels at least 200 are treated as free. The implementation does not honor every map-YAML occupancy/negate setting, and final coordinate conversion does not account for map-origin yaw. Use an appropriate zero-yaw map and verify its interpretation. Do not claim support for arbitrary map formats or rotated map origins. It assumes planar laser offsets; no general TF lookup substitutes for correct extrinsics.

A low score can still produce a published pose with increased covariance. Receiving `/initialpose` is not proof that the estimate is correct. Symmetric scenes, sparse scans, stale odometry, incorrect maps or extrinsics can produce wrong estimates. Source-author timing/accuracy notes are unverified estimates, not LucSys specifications.

## Check and troubleshoot

Confirm map/image readability and scan contents first. Compare the output with independently known observations in RViz or recorded data; inspect covariance and scene ambiguity. Test repeated restarts, invalid/no scans, wrong map and odometry timing before downstream use. Disable debug-image output when storing site imagery is inappropriate.

For a missing installed configuration, check that this prepared version's packaging patch is present: it installs the YAML and declares launch dependencies. For missing modules, resolve the manifest rather than copying proprietary SDKs. For wrong poses, check origin yaw, image semantics, offsets and timestamp alignment before considering algorithm changes. No runtime-performance or vehicle-safety claim follows from the static checks.
