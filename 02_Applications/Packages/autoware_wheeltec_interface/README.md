# autoware_wheeltec_interface

Vehicle adapter between Autoware control/vehicle messages and the supplied chassis interfaces.

## Scope and status

Orin Autoware / Humble source snapshot; Autoware API match required. Package version: `0.0.0`. LucSys model mapping: **Unknown** unless the shared compatibility matrix explicitly confirms it.

`SOURCE_AVAILABLE`, `DOCUMENTED`. Static preparation checks are recorded in the shared validation summary. `BUILD_VERIFIED`, `RUNTIME_VERIFIED`, `HARDWARE_VERIFIED`: **not established**. Factory preinstallation: **Unknown**.

Orin Autoware snapshot 20260903. Requires the matched Autoware message/API versions; this is not the complete Autoware stack and not verified against generic Humble packages.

## Dependencies and installation

Shared setup: [Quick Start](../../Guides/Quick_Start.md). Select packages for your platform; do not build all platform-specific examples indiscriminately.

Repository-provided dependencies: None identified directly.

Declared/build/launch dependencies outside this selection: `ament_copyright`, `ament_flake8`, `ament_pep257`, `autoware_control_msgs`, `autoware_vehicle_msgs`, `dbw_ford_msgs`, `geometry_msgs`, `nav2_msgs`, `nav_msgs`, `python3-pytest`, `rclpy`, `std_msgs`, `tier4_vehicle_msgs`. Launch dependencies include optional sensor/platform branches; choose the branch before installing. Resolve official ROS packages through the matching ROS distribution, and obtain board SDKs from their rights holders.

Additional imported Python modules: `autoware_control_msgs`, `autoware_vehicle_msgs`, `geometry_msgs`, `nav_msgs`, `rclpy`, `std_msgs`, `tier4_vehicle_msgs`. Not all Python names are ROS package or pip distribution names; `cv2` is OpenCV, `yaml` is PyYAML, `PIL` is Pillow and `serial` is pyserial. Do not install similarly named unverified packages.

After provisioning the dependencies in a reviewed ROS 2 workspace:

```bash
colcon build --symlink-install --packages-up-to autoware_wheeltec_interface
source install/setup.bash
```

This is an installation recipe, not a claim that a ROS build was performed locally.

## Entry points

- `ros2 run autoware_wheeltec_interface autoware_wheeltec_interface` — `autoware_wheeltec_interface.autoware_wheeltec_interface:main`

These commands can start motion, sensors or network clients. First inspect launch choices, command ownership and frames; use controlled testing with the actual robot configuration.

## Interfaces and configuration

The following table traces endpoint construction to the retained source. Expressions are literal source expressions, including dynamically configured names; it is not a runtime-discovered topic list.

| Source | Endpoint construction |
|---|---|
| [autoware_wheeltec_interface/autoware_wheeltec_interface.py:21](autoware_wheeltec_interface/autoware_wheeltec_interface.py#L21) | `create_publisher: Twist, '/cmd_vel', 10` |
| [autoware_wheeltec_interface/autoware_wheeltec_interface.py:23](autoware_wheeltec_interface/autoware_wheeltec_interface.py#L23) | `create_publisher: VelocityReport, '/vehicle/status/velocity_status', 10` |
| [autoware_wheeltec_interface/autoware_wheeltec_interface.py:24](autoware_wheeltec_interface/autoware_wheeltec_interface.py#L24) | `create_publisher: TurnIndicatorsReport, '/vehicle/status/turn_indicators_status', 10` |
| [autoware_wheeltec_interface/autoware_wheeltec_interface.py:25](autoware_wheeltec_interface/autoware_wheeltec_interface.py#L25) | `create_publisher: HazardLightsReport, '/vehicle/status/hazard_lights_status', 10` |
| [autoware_wheeltec_interface/autoware_wheeltec_interface.py:26](autoware_wheeltec_interface/autoware_wheeltec_interface.py#L26) | `create_publisher: GearReport, '/vehicle/status/gear_status', 10` |
| [autoware_wheeltec_interface/autoware_wheeltec_interface.py:27](autoware_wheeltec_interface/autoware_wheeltec_interface.py#L27) | `create_publisher: SteeringReport, '/vehicle/status/steering_status', 10` |
| [autoware_wheeltec_interface/autoware_wheeltec_interface.py:28](autoware_wheeltec_interface/autoware_wheeltec_interface.py#L28) | `create_publisher: ControlModeReport, '/vehicle/status/control_mode', 10` |
| [autoware_wheeltec_interface/autoware_wheeltec_interface.py:31](autoware_wheeltec_interface/autoware_wheeltec_interface.py#L31) | `create_subscription: Control, '/control/command/control_cmd', self.callback_control` |
| [autoware_wheeltec_interface/autoware_wheeltec_interface.py:32](autoware_wheeltec_interface/autoware_wheeltec_interface.py#L32) | `create_subscription: GearCommand, '/control/command/gear_cmd', self.callback_gearmode` |
| [autoware_wheeltec_interface/autoware_wheeltec_interface.py:33](autoware_wheeltec_interface/autoware_wheeltec_interface.py#L33) | `create_service: ControlModeCommand, '/control/control_mode_request', self.callback_controlmode` |
| [autoware_wheeltec_interface/autoware_wheeltec_interface.py:34](autoware_wheeltec_interface/autoware_wheeltec_interface.py#L34) | `create_subscription: TurnIndicatorsCommand, '/control/command/turn_indicators_cmd', self.callback_turn_signal` |
| [autoware_wheeltec_interface/autoware_wheeltec_interface.py:35](autoware_wheeltec_interface/autoware_wheeltec_interface.py#L35) | `create_subscription: Odometry, '/sensing/odom', self.callback_odom` |

Sample maps, calibration, frames, gains, battery thresholds and sensor values are source examples. They have not been tuned for another chassis. Runtime prompts and interface string values retain their original language where translation would change behavior.

## Maintenance and usage

Maintained by LucSys Robotics. See [NOTICE.md](NOTICE.md), the [Software Usage policy](../../../SOFTWARE_USE_POLICY.md) and [technical changes](../../Guides/Preparation_Changes.md). Original third-party licenses and attribution remain applicable. Source availability does not establish hardware compatibility, safety or preinstallation.
