# wheeltec_joy

Joystick-to-velocity ROS node and launch integration.

## Scope and status

ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903. Package version: `0.0.0`. LucSys model mapping: **Unknown** unless the shared compatibility matrix explicitly confirms it.

`SOURCE_AVAILABLE`, `DOCUMENTED`. Static preparation checks are recorded in the shared validation summary. `BUILD_VERIFIED`, `RUNTIME_VERIFIED`, `HARDWARE_VERIFIED`: **not established**. Factory preinstallation: **Unknown**.

Requires joy and a matching joystick mapping. Command arbitration is a deployment responsibility.

## Dependencies and installation

Shared setup: [Quick Start](../../Guides/Quick_Start.md). Select packages for your platform; do not build all platform-specific examples indiscriminately.

Repository-provided dependencies: `turn_on_wheeltec_robot`.

Declared/build/launch dependencies outside this selection: `ament_cmake`, `ament_index_python`, `ament_lint_auto`, `ament_lint_common`, `geometry_msgs`, `joy`, `launch`, `launch_ros`, `rclcpp`, `sensor_msgs`. Launch dependencies include optional sensor/platform branches; choose the branch before installing. Resolve official ROS packages through the matching ROS distribution, and obtain board SDKs from their rights holders.

Additional imported Python modules: `ament_index_python`, `launch`, `launch_ros`. Not all Python names are ROS package or pip distribution names; `cv2` is OpenCV, `yaml` is PyYAML, `PIL` is Pillow and `serial` is pyserial. Do not install similarly named unverified packages.

After provisioning the dependencies in a reviewed ROS 2 workspace:

```bash
colcon build --symlink-install --packages-up-to wheeltec_joy
source install/setup.bash
```

This is an installation recipe, not a claim that a ROS build was performed locally.

## Entry points

- `ros2 run wheeltec_joy wheeltec_joy`
- [launch/only_joy.launch.py](launch/only_joy.launch.py) — `ros2 launch wheeltec_joy only_joy.launch.py`; inspect its arguments and prerequisites first.
- [launch/wheeltec_joy.launch.py](launch/wheeltec_joy.launch.py) — `ros2 launch wheeltec_joy wheeltec_joy.launch.py`; inspect its arguments and prerequisites first.

These commands can start motion, sensors or network clients. First inspect launch choices, command ownership and frames; use controlled testing with the actual robot configuration.

## Interfaces and configuration

The following table traces endpoint construction to the retained source. Expressions are literal source expressions, including dynamically configured names; it is not a runtime-discovered topic list.

| Source | Endpoint construction |
|---|---|
| [src/wheeltec_joy_control.cpp:36](src/wheeltec_joy_control.cpp#L36) | `C++ endpoint: pub =  this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);` |
| [src/wheeltec_joy_control.cpp:37](src/wheeltec_joy_control.cpp#L37) | `C++ endpoint: sub =  this->create_subscription<sensor_msgs::msg::Joy>("/joy", 10, std::bind(&wheeltec_joy::callback, this, _1)); // Subscribe to joystick data.` |

Sample maps, calibration, frames, gains, battery thresholds and sensor values are source examples. They have not been tuned for another chassis. Runtime prompts and interface string values retain their original language where translation would change behavior.

## Maintenance and usage

Maintained by LucSys Robotics. See [NOTICE.md](NOTICE.md), the [Software Usage policy](../../../SOFTWARE_USE_POLICY.md) and [technical changes](../../Guides/Preparation_Changes.md). Original third-party licenses and attribution remain applicable. Source availability does not establish hardware compatibility, safety or preinstallation.
