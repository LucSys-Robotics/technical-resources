# ultralytics_ros2

Camera-image detection wrapper producing ROS detection results using Ultralytics.

## Scope and status

ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903. Package version: `0.0.0`. LucSys model mapping: **Unknown** unless the shared compatibility matrix explicitly confirms it.

`SOURCE_AVAILABLE`, `DOCUMENTED`. Static preparation checks are recorded in the shared validation summary. `BUILD_VERIFIED`, `RUNTIME_VERIFIED`, `HARDWARE_VERIFIED`: **not established**. Factory preinstallation: **Unknown**.

Python Ultralytics and user-selected weights are external and retain their own AGPL/enterprise or model-specific terms. The Software Usage policy does not remove those obligations. No weights are bundled.

## Dependencies and installation

Shared setup: [Quick Start](../../Guides/Quick_Start.md). Select packages for your platform; do not build all platform-specific examples indiscriminately.

Repository-provided dependencies: None identified directly.

Declared/build/launch dependencies outside this selection: `ament_copyright`, `ament_flake8`, `ament_pep257`, `ament_python`, `cv_bridge`, `launch`, `launch_ros`, `python3-numpy`, `python3-opencv`, `python3-pytest`, `rclpy`, `sensor_msgs`, `ultralytics`, `vision_msgs`. Launch dependencies include optional sensor/platform branches; choose the branch before installing. Resolve official ROS packages through the matching ROS distribution, and obtain board SDKs from their rights holders.

Additional imported Python modules: `cv2`, `cv_bridge`, `launch`, `launch_ros`, `numpy`, `rclpy`, `sensor_msgs`, `ultralytics`, `vision_msgs`. Not all Python names are ROS package or pip distribution names; `cv2` is OpenCV, `yaml` is PyYAML, `PIL` is Pillow and `serial` is pyserial. Do not install similarly named unverified packages.

After provisioning the dependencies in a reviewed ROS 2 workspace:

```bash
colcon build --symlink-install --packages-up-to ultralytics_ros2
source install/setup.bash
```

This is an installation recipe, not a claim that a ROS build was performed locally.

## Entry points

- `ros2 run ultralytics_ros2 detection_node` — `ultralytics_ros2.detection_node:main`
- [launch/yolo.launch.py](launch/yolo.launch.py) — `ros2 launch ultralytics_ros2 yolo.launch.py`; inspect its arguments and prerequisites first.

These commands can start motion, sensors or network clients. First inspect launch choices, command ownership and frames; use controlled testing with the actual robot configuration.

## Interfaces and configuration

The following table traces endpoint construction to the retained source. Expressions are literal source expressions, including dynamically configured names; it is not a runtime-discovered topic list.

| Source | Endpoint construction |
|---|---|
| [ultralytics_ros2/detection_node.py:41](ultralytics_ros2/detection_node.py#L41) | `create_subscription: Image, input_topic, self.image_callback` |
| [ultralytics_ros2/detection_node.py:42](ultralytics_ros2/detection_node.py#L42) | `create_publisher: Image, 'detected_image', 10` |
| [ultralytics_ros2/detection_node.py:43](ultralytics_ros2/detection_node.py#L43) | `create_publisher: Detection2DArray, 'detections', 10` |

Remaining original absolute-path references (review/override or edit a local configuration before use): `launch/yolo.launch.py:11`. Paths are retained where changing them could alter application behavior; no workstation layout is promised.

Sample maps, calibration, frames, gains, battery thresholds and sensor values are source examples. They have not been tuned for another chassis. Runtime prompts and interface string values retain their original language where translation would change behavior.

## Maintenance and usage

Maintained by LucSys Robotics. See [NOTICE.md](NOTICE.md), the [Software Usage policy](../../../SOFTWARE_USE_POLICY.md) and [technical changes](../../Guides/Preparation_Changes.md). Original third-party licenses and attribution remain applicable. Source availability does not establish hardware compatibility, safety or preinstallation.
