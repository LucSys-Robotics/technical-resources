# auto_recharge_ros2

Nav2 return to a recorded charger pose, infrared docking handoff, charging feedback and filtered low-voltage return.

## Scope and status

ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903. Package version: `0.0.0`. LucSys model mapping: **Unknown** unless the shared compatibility matrix explicitly confirms it.

`SOURCE_AVAILABLE`, `DOCUMENTED`. Static preparation checks are recorded in the shared validation summary. `BUILD_VERIFIED`, `RUNTIME_VERIFIED`, `HARDWARE_VERIFIED`: **not established**. Factory preinstallation: **Unknown**.

Matched charger, infrared receiver, controller firmware, battery type and feedback are required. /set_charge uses turtlesim/Spawn; its server is commented out in the inspected base driver. The q/low-voltage topic path and t/y service test path are distinct. Do not assume the service test works.

## Dependencies and installation

Shared setup: [Quick Start](../../Guides/Quick_Start.md). Select packages for your platform; do not build all platform-specific examples indiscriminately.

Repository-provided dependencies: None identified directly.

Declared/build/launch dependencies outside this selection: `ament_copyright`, `ament_flake8`, `ament_pep257`, `geometry_msgs`, `nav2_simple_commander`, `nav_msgs`, `python3-pytest`, `python3-yaml`, `rclpy`, `std_msgs`, `turtlesim`, `visualization_msgs`. Launch dependencies include optional sensor/platform branches; choose the branch before installing. Resolve official ROS packages through the matching ROS distribution, and obtain board SDKs from their rights holders.

Additional imported Python modules: `geometry_msgs`, `nav2_simple_commander`, `nav_msgs`, `rclpy`, `std_msgs`, `turtlesim`, `visualization_msgs`, `yaml`. Not all Python names are ROS package or pip distribution names; `cv2` is OpenCV, `yaml` is PyYAML, `PIL` is Pillow and `serial` is pyserial. Do not install similarly named unverified packages.

After provisioning the dependencies in a reviewed ROS 2 workspace:

```bash
colcon build --symlink-install --packages-up-to auto_recharge_ros2
source install/setup.bash
```

This is an installation recipe, not a claim that a ROS build was performed locally.

## Entry points

- `ros2 run auto_recharge_ros2 auto_recharge` — `auto_recharge_ros2.auto_recharger:main`

These commands can start motion, sensors or network clients. First inspect launch choices, command ownership and frames; use controlled testing with the actual robot configuration.

## Interfaces and configuration

The following table traces endpoint construction to the retained source. Expressions are literal source expressions, including dynamically configured names; it is not a runtime-discovered topic list.

| Source | Endpoint construction |
|---|---|
| [auto_recharge_ros2/auto_recharger.py:153](auto_recharge_ros2/auto_recharger.py#L153) | `create_publisher: Int8, '/chassis_security', 10` |
| [auto_recharge_ros2/auto_recharger.py:156](auto_recharge_ros2/auto_recharger.py#L156) | `create_publisher: MarkerArray, '/goal_marker', 10` |
| [auto_recharge_ros2/auto_recharger.py:159](auto_recharge_ros2/auto_recharger.py#L159) | `create_publisher: Int8, 'robot_recharge_flag', 5` |
| [auto_recharge_ros2/auto_recharger.py:162](auto_recharge_ros2/auto_recharger.py#L162) | `create_publisher: Twist, '/cmd_vel', 5` |
| [auto_recharge_ros2/auto_recharger.py:165](auto_recharge_ros2/auto_recharger.py#L165) | `create_subscription: Float32, 'PowerVoltage', self.Voltage_callback` |
| [auto_recharge_ros2/auto_recharger.py:168](auto_recharge_ros2/auto_recharger.py#L168) | `create_subscription: Bool, 'robot_charging_flag', self.Charging_Flag_callback` |
| [auto_recharge_ros2/auto_recharger.py:171](auto_recharge_ros2/auto_recharger.py#L171) | `create_subscription: Float32, 'robot_charging_current', self.Charging_Current_callback` |
| [auto_recharge_ros2/auto_recharger.py:174](auto_recharge_ros2/auto_recharger.py#L174) | `create_subscription: UInt8, 'robot_red_flag', self.RED_Flag_callback` |
| [auto_recharge_ros2/auto_recharger.py:177](auto_recharge_ros2/auto_recharger.py#L177) | `create_subscription: PoseStamped, '/charger_position_update', self.Position_Update_callback` |
| [auto_recharge_ros2/auto_recharger.py:180](auto_recharge_ros2/auto_recharger.py#L180) | `create_subscription: Odometry, '/odom', self.Odom_callback` |
| [auto_recharge_ros2/auto_recharger.py:183](auto_recharge_ros2/auto_recharger.py#L183) | `create_client: Spawn, '/set_charge'` |

Configuration files: [robot_info.yaml](robot_info.yaml).

Remaining original absolute-path references (review/override or edit a local configuration before use): `auto_recharge_ros2/auto_recharger.py:50`, `auto_recharge_ros2/auto_recharger.py:51`. Paths are retained where changing them could alter application behavior; no workstation layout is promised.

Sample maps, calibration, frames, gains, battery thresholds and sensor values are source examples. They have not been tuned for another chassis. Runtime prompts and interface string values retain their original language where translation would change behavior.

## Maintenance and usage

Maintained by LucSys Robotics. See [NOTICE.md](NOTICE.md), the [Software Usage policy](../../../SOFTWARE_USE_POLICY.md) and [technical changes](../../Guides/Preparation_Changes.md). Original third-party licenses and attribution remain applicable. Source availability does not establish hardware compatibility, safety or preinstallation.

## LSEC130 setup

See [portable configuration and current commands](../../../01_Products/LSEC130/04_ROS2/README.md). Terminal messages are translated to English; runtime control logic and interface strings are retained. Existing path defaults remain available for compatibility; use the documented environment overrides for new installations.
