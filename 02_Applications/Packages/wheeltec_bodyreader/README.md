# wheeltec_bodyreader

Horizon perception-target postprocessing for body posture/fall events and associated motion outputs.

## Scope and status

X5 TROS / Humble source snapshot; cross-platform Unverified. Package version: `0.0.0`. LucSys model mapping: **Unknown** unless the shared compatibility matrix explicitly confirms it.

`SOURCE_AVAILABLE`, `DOCUMENTED`. Static preparation checks are recorded in the shared validation summary. `BUILD_VERIFIED`, `RUNTIME_VERIFIED`, `HARDWARE_VERIFIED`: **not established**. Factory preinstallation: **Unknown**.

X5 TROS snapshot 20260612. Horizon Apache headers retained. Requires ai_msgs and a separately installed matching perception pipeline; does not include a detection model. /cmd_vel output requires controlled testing.

## Dependencies and installation

Shared setup: [Quick Start](../../Guides/Quick_Start.md). Select packages for your platform; do not build all platform-specific examples indiscriminately.

Repository-provided dependencies: `wheeltec_bodymsg`.

Declared/build/launch dependencies outside this selection: `ai_msgs`, `ament_cmake`, `ament_lint_auto`, `ament_lint_common`, `geometry_msgs`, `rclcpp`, `std_msgs`. Launch dependencies include optional sensor/platform branches; choose the branch before installing. Resolve official ROS packages through the matching ROS distribution, and obtain board SDKs from their rights holders.

Additional imported Python modules: None. Not all Python names are ROS package or pip distribution names; `cv2` is OpenCV, `yaml` is PyYAML, `PIL` is Pillow and `serial` is pyserial. Do not install similarly named unverified packages.

After provisioning the dependencies in a reviewed ROS 2 workspace:

```bash
colcon build --symlink-install --packages-up-to wheeltec_bodyreader
source install/setup.bash
```

This is an installation recipe, not a claim that a ROS build was performed locally.

## Entry points

- `ros2 run wheeltec_bodyreader wheeltec_bodyreader`

These commands can start motion, sensors or network clients. First inspect launch choices, command ownership and frames; use controlled testing with the actual robot configuration.

## Interfaces and configuration

The following table traces endpoint construction to the retained source. Expressions are literal source expressions, including dynamically configured names; it is not a runtime-discovered topic list.

| Source | Endpoint construction |
|---|---|
| [src/body_callback.cpp:24](src/body_callback.cpp#L24) | `C++ endpoint: sub_bodyposture = this->create_subscription<wheeltec_bodymsg::msg::Bodyposture>(` |
| [src/body_callback.cpp:26](src/body_callback.cpp#L26) | `C++ endpoint: pub_cmdvel =this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);` |
| [src/hobot_falldown_detection.cpp:49](src/hobot_falldown_detection.cpp#L49) | `C++ endpoint: subscription_ = this->create_subscription<ai_msgs::msg::PerceptionTargets>(` |
| [src/hobot_falldown_detection.cpp:53](src/hobot_falldown_detection.cpp#L53) | `C++ endpoint: falldown_publisher_ =this->create_publisher<ai_msgs::msg::PerceptionTargets>(msg_falldown_topic_name, 10);` |
| [src/hobot_falldown_detection.cpp:55](src/hobot_falldown_detection.cpp#L55) | `C++ endpoint: pub_cmdvel =this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);` |
| [src/hobot_falldown_detection.cpp:57](src/hobot_falldown_detection.cpp#L57) | `C++ endpoint: bodyposture_publisher_ =this->create_publisher<wheeltec_bodymsg::msg::Bodyposture>("/bodyposture_event", 10);` |

Sample maps, calibration, frames, gains, battery thresholds and sensor values are source examples. They have not been tuned for another chassis. Runtime prompts and interface string values retain their original language where translation would change behavior.

## Maintenance and usage

Maintained by LucSys Robotics. See [NOTICE.md](NOTICE.md), the [Software Usage policy](../../../SOFTWARE_USE_POLICY.md) and [technical changes](../../Guides/Preparation_Changes.md). Original third-party licenses and attribution remain applicable. Source availability does not establish hardware compatibility, safety or preinstallation.
