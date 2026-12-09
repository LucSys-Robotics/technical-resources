# wheeltec_robot_kcf

KCF/FHOG visual target tracking and original tracking/controller wrappers.

## Scope and status

ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903. Package version: `0.0.0`. LucSys model mapping: **Unknown** unless the shared compatibility matrix explicitly confirms it.

`SOURCE_AVAILABLE`, `DOCUMENTED`. Static preparation checks are recorded in the shared validation summary. `BUILD_VERIFIED`, `RUNTIME_VERIFIED`, `HARDWARE_VERIFIED`: **not established**. Factory preinstallation: **Unknown**.

Requires OpenCV, camera topics and calibration. BSD/OpenCV notices remain in source headers. PID parameters and tracking/control calculations are unchanged.

## Dependencies and installation

Shared setup: [Quick Start](../../Guides/Quick_Start.md). Select packages for your platform; do not build all platform-specific examples indiscriminately.

Repository-provided dependencies: `turn_on_wheeltec_robot`.

Declared/build/launch dependencies outside this selection: `ament_cmake`, `ament_index_python`, `ament_lint_auto`, `ament_lint_common`, `cv_bridge`, `geometry_msgs`, `image_transport`, `launch`, `launch_ros`, `rclcpp`, `sensor_msgs`, `std_msgs`. Launch dependencies include optional sensor/platform branches; choose the branch before installing. Resolve official ROS packages through the matching ROS distribution, and obtain board SDKs from their rights holders.

Additional imported Python modules: `ament_index_python`, `launch`, `launch_ros`. Not all Python names are ROS package or pip distribution names; `cv2` is OpenCV, `yaml` is PyYAML, `PIL` is Pillow and `serial` is pyserial. Do not install similarly named unverified packages.

After provisioning the dependencies in a reviewed ROS 2 workspace:

```bash
colcon build --symlink-install --packages-up-to wheeltec_robot_kcf
source install/setup.bash
```

This is an installation recipe, not a claim that a ROS build was performed locally.

## Entry points

- `ros2 run wheeltec_robot_kcf run_tracker_node`
- `ros2 run wheeltec_robot_kcf run_tracker_model`
- [launch/wheeltec_robot_kcf.launch.py](launch/wheeltec_robot_kcf.launch.py) — `ros2 launch wheeltec_robot_kcf wheeltec_robot_kcf.launch.py`; inspect its arguments and prerequisites first.

These commands can start motion, sensors or network clients. First inspect launch choices, command ownership and frames; use controlled testing with the actual robot configuration.

## Interfaces and configuration

The following table traces endpoint construction to the retained source. Expressions are literal source expressions, including dynamically configured names; it is not a runtime-discovered topic list.

| Source | Endpoint construction |
|---|---|
| [src/run_tracker_model.cpp:35](src/run_tracker_model.cpp#L35) | `C++ endpoint: rgb_sub_   = this->create_subscription<sensor_msgs::msg::Image>(` |
| [src/run_tracker_model.cpp:38](src/run_tracker_model.cpp#L38) | `C++ endpoint: depth_sub_ = this->create_subscription<sensor_msgs::msg::Image>(` |
| [src/run_tracker_model.cpp:41](src/run_tracker_model.cpp#L41) | `C++ endpoint: image_pub_ = this->create_publisher<sensor_msgs::msg::Image>("/KCF_image", 10);` |
| [src/run_tracker_model.cpp:42](src/run_tracker_model.cpp#L42) | `C++ endpoint: vel_pub_   = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);` |
| [include/wheeltec_robot_kcf/run_tracker.h:71](include/wheeltec_robot_kcf/run_tracker.h#L71) | `C++ endpoint: image_sub_=this->create_subscription<sensor_msgs::msg::Image>("/camera/color/image_raw",1,std::bind(&ImageConverter::imageCb,this,_1));` |
| [include/wheeltec_robot_kcf/run_tracker.h:72](include/wheeltec_robot_kcf/run_tracker.h#L72) | `C++ endpoint: depth_sub_=this->create_subscription<sensor_msgs::msg::Image>("/camera/depth/image_raw",1,std::bind(&ImageConverter::depthCb,this,_1));` |
| [include/wheeltec_robot_kcf/run_tracker.h:74](include/wheeltec_robot_kcf/run_tracker.h#L74) | `C++ endpoint: image_pub_=this->create_publisher<sensor_msgs::msg::Image>("/KCF_image",1);` |
| [include/wheeltec_robot_kcf/run_tracker.h:75](include/wheeltec_robot_kcf/run_tracker.h#L75) | `C++ endpoint: vel_pub_ =this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel",1);` |

Sample maps, calibration, frames, gains, battery thresholds and sensor values are source examples. They have not been tuned for another chassis. Runtime prompts and interface string values retain their original language where translation would change behavior.

## Maintenance and usage

Maintained by LucSys Robotics. See [NOTICE.md](NOTICE.md), the [Software Usage policy](../../../SOFTWARE_USE_POLICY.md) and [technical changes](../../Guides/Preparation_Changes.md). Original third-party licenses and attribution remain applicable. Source availability does not establish hardware compatibility, safety or preinstallation.
