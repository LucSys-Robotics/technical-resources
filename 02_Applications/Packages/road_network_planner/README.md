# road_network_planner

RViz point-based road-network editing, GeoJSON persistence, graph route selection and Nav2 execution with costmap checks.

## Scope and status

ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903. Package version: `1.0.0`. LucSys model mapping: **Unknown** unless the shared compatibility matrix explicitly confirms it.

`SOURCE_AVAILABLE`, `DOCUMENTED`. Static preparation checks are recorded in the shared validation summary. `BUILD_VERIFIED`, `RUNTIME_VERIFIED`, `HARDWARE_VERIFIED`: **not established**. Factory preinstallation: **Unknown**.

Set LUCSYS_ROADNET_FILE to a writable GeoJSON path or override roadnet_file. Create its parent directory first. The original script used a nonexistent hard-coded map directory; maps are now installed. A map and Nav2 costmaps are required.

## Dependencies and installation

Shared setup: [Quick Start](../../Guides/Quick_Start.md). Select packages for your platform; do not build all platform-specific examples indiscriminately.

Repository-provided dependencies: `turn_on_wheeltec_robot`, `wheeltec_nav2`.

Declared/build/launch dependencies outside this selection: `ament_cmake`, `ament_cmake_python`, `ament_index_python`, `ament_lint_auto`, `ament_lint_common`, `geometry_msgs`, `launch`, `launch_ros`, `nav2_simple_commander`, `nav_msgs`, `python3-scipy`, `python3-yaml`, `rclpy`, `scipy`, `std_msgs`, `std_srvs`, `tf2_ros`, `visualization_msgs`. Launch dependencies include optional sensor/platform branches; choose the branch before installing. Resolve official ROS packages through the matching ROS distribution, and obtain board SDKs from their rights holders.

Additional imported Python modules: `ament_index_python`, `geometry_msgs`, `launch`, `launch_ros`, `nav2_simple_commander`, `nav_msgs`, `rclpy`, `scipy`, `std_msgs`, `std_srvs`, `tf2_ros`, `visualization_msgs`, `yaml`. Not all Python names are ROS package or pip distribution names; `cv2` is OpenCV, `yaml` is PyYAML, `PIL` is Pillow and `serial` is pyserial. Do not install similarly named unverified packages.

After provisioning the dependencies in a reviewed ROS 2 workspace:

```bash
colcon build --symlink-install --packages-up-to road_network_planner
source install/setup.bash
```

This is an installation recipe, not a claim that a ROS build was performed locally.

## Entry points

- `ros2 run road_network_planner manual_network_editor.py`
- [launch/manual_editor_launch.py](launch/manual_editor_launch.py) — `ros2 launch road_network_planner manual_editor_launch.py`; inspect its arguments and prerequisites first.
- [launch/manual_editor_model_launch.py](launch/manual_editor_model_launch.py) — `ros2 launch road_network_planner manual_editor_model_launch.py`; inspect its arguments and prerequisites first.

These commands can start motion, sensors or network clients. First inspect launch choices, command ownership and frames; use controlled testing with the actual robot configuration.

## Interfaces and configuration

The following table traces endpoint construction to the retained source. Expressions are literal source expressions, including dynamically configured names; it is not a runtime-discovered topic list.

| Source | Endpoint construction |
|---|---|
| [scripts/manual_network_editor.py:72](scripts/manual_network_editor.py#L72) | `create_publisher: Marker, 'road_network/waypoint_marker', 10` |
| [scripts/manual_network_editor.py:73](scripts/manual_network_editor.py#L73) | `create_publisher: Marker, 'road_network/edge_marker', 10` |
| [scripts/manual_network_editor.py:74](scripts/manual_network_editor.py#L74) | `create_publisher: Marker, 'road_network/path_marker', 10` |
| [scripts/manual_network_editor.py:75](scripts/manual_network_editor.py#L75) | `create_publisher: String, '/action_feedback', 5` |
| [scripts/manual_network_editor.py:78](scripts/manual_network_editor.py#L78) | `create_subscription: PointStamped, '/clicked_point', self.handle_clicked_point` |
| [scripts/manual_network_editor.py:81](scripts/manual_network_editor.py#L81) | `create_subscription: PoseStamped, '/goal_pose', self.handle_goal_pose` |
| [scripts/manual_network_editor.py:84](scripts/manual_network_editor.py#L84) | `create_subscription: OccupancyGrid, '/global_costmap/costmap', self.global_costmap_callback` |
| [scripts/manual_network_editor.py:87](scripts/manual_network_editor.py#L87) | `create_subscription: PoseStamped, 'road_net_nav', self.nav_callback` |
| [scripts/manual_network_editor.py:90](scripts/manual_network_editor.py#L90) | `create_subscription: Int16MultiArray, 'road_net_nav_id', self.id_nav_callback` |
| [scripts/manual_network_editor.py:93](scripts/manual_network_editor.py#L93) | `create_subscription: Bool, '/cancel_net_nav', self.cancel_nav_callback` |
| [scripts/manual_network_editor.py:97](scripts/manual_network_editor.py#L97) | `create_service: Trigger, 'road_network/save_network', self.handle_save_network` |
| [scripts/manual_network_editor.py:100](scripts/manual_network_editor.py#L100) | `create_service: Trigger, 'road_network/load_network', self.handle_load_network` |
| [scripts/manual_network_editor.py:103](scripts/manual_network_editor.py#L103) | `create_service: Trigger, 'road_network/clear_network', self.handle_clear_network` |
| [scripts/manual_network_editor.py:124](scripts/manual_network_editor.py#L124) | `create_service: SetBool, 'road_network/set_edit_mode', self.handle_set_edit_mode` |

Configuration files: [config/road_network_params.yaml](config/road_network_params.yaml).

Remaining original absolute-path references (review/override or edit a local configuration before use): `launch/manual_editor_launch.py:34`, `launch/manual_editor_launch.py:55`, `launch/manual_editor_model_launch.py:34`, `launch/manual_editor_model_launch.py:55`. Paths are retained where changing them could alter application behavior; no workstation layout is promised.

Sample maps, calibration, frames, gains, battery thresholds and sensor values are source examples. They have not been tuned for another chassis. Runtime prompts and interface string values retain their original language where translation would change behavior.

## Maintenance and usage

Maintained by LucSys Robotics. See [NOTICE.md](NOTICE.md), the [Software Usage policy](../../../SOFTWARE_USE_POLICY.md) and [technical changes](../../Guides/Preparation_Changes.md). Original third-party licenses and attribution remain applicable. Source availability does not establish hardware compatibility, safety or preinstallation.
