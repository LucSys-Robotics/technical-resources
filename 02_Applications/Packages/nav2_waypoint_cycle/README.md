# nav2_waypoint_cycle

Publish and cycle selected navigation goal poses using the original goal/result interfaces.

## Scope and status

ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903. Package version: `0.0.0`. LucSys model mapping: **Unknown** unless the shared compatibility matrix explicitly confirms it.

`SOURCE_AVAILABLE`, `DOCUMENTED`. Static preparation checks are recorded in the shared validation summary. `BUILD_VERIFIED`, `RUNTIME_VERIFIED`, `HARDWARE_VERIFIED`: **not established**. Factory preinstallation: **Unknown**.

Requires a running compatible Nav2 goal interface and localization. It is not a production task scheduler.

## Dependencies and installation

Shared setup: [Quick Start](../../Guides/Quick_Start.md). Select packages for your platform; do not build all platform-specific examples indiscriminately.

Repository-provided dependencies: None identified directly.

Declared/build/launch dependencies outside this selection: `action_msgs`, `ament_copyright`, `ament_flake8`, `ament_pep257`, `geometry_msgs`, `python3-pytest`, `rclpy`, `visualization_msgs`. Launch dependencies include optional sensor/platform branches; choose the branch before installing. Resolve official ROS packages through the matching ROS distribution, and obtain board SDKs from their rights holders.

Additional imported Python modules: `action_msgs`, `geometry_msgs`, `rclpy`, `visualization_msgs`. Not all Python names are ROS package or pip distribution names; `cv2` is OpenCV, `yaml` is PyYAML, `PIL` is Pillow and `serial` is pyserial. Do not install similarly named unverified packages.

After provisioning the dependencies in a reviewed ROS 2 workspace:

```bash
colcon build --symlink-install --packages-up-to nav2_waypoint_cycle
source install/setup.bash
```

This is an installation recipe, not a claim that a ROS build was performed locally.

## Entry points

- `ros2 run nav2_waypoint_cycle nav2_waypoint_cycle` — `nav2_waypoint_cycle.waypoint_cycle:main`

These commands can start motion, sensors or network clients. First inspect launch choices, command ownership and frames; use controlled testing with the actual robot configuration.

## Interfaces and configuration

The following table traces endpoint construction to the retained source. Expressions are literal source expressions, including dynamically configured names; it is not a runtime-discovered topic list.

| Source | Endpoint construction |
|---|---|
| [nav2_waypoint_cycle/waypoint_cycle.py:21](nav2_waypoint_cycle/waypoint_cycle.py#L21) | `create_publisher: MarkerArray, '/path_point', 100` |
| [nav2_waypoint_cycle/waypoint_cycle.py:22](nav2_waypoint_cycle/waypoint_cycle.py#L22) | `create_publisher: PoseStamped, '/goal_pose', 10` |
| [nav2_waypoint_cycle/waypoint_cycle.py:23](nav2_waypoint_cycle/waypoint_cycle.py#L23) | `create_subscription: PointStamped, '/clicked_point', self.click_callback` |
| [nav2_waypoint_cycle/waypoint_cycle.py:24](nav2_waypoint_cycle/waypoint_cycle.py#L24) | `create_subscription: GoalStatusArray, 'navigate_to_pose/_action/status', self.pose_callback` |

Sample maps, calibration, frames, gains, battery thresholds and sensor values are source examples. They have not been tuned for another chassis. Runtime prompts and interface string values retain their original language where translation would change behavior.

## Maintenance and usage

Maintained by LucSys Robotics. See [NOTICE.md](NOTICE.md), the [Software Usage policy](../../../SOFTWARE_USE_POLICY.md) and [technical changes](../../Guides/Preparation_Changes.md). Original third-party licenses and attribution remain applicable. Source availability does not establish hardware compatibility, safety or preinstallation.
