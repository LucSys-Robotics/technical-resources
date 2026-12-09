# largemodel

Cloud/multimodal model client and ROS action service connecting language decisions to navigation and robot actions.

## Scope and status

ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903. Package version: `0.0.0`. LucSys model mapping: **Unknown** unless the shared compatibility matrix explicitly confirms it.

`SOURCE_AVAILABLE`, `DOCUMENTED`. Static preparation checks are recorded in the shared validation summary. `BUILD_VERIFIED`, `RUNTIME_VERIFIED`, `HARDWARE_VERIFIED`: **not established**. Factory preinstallation: **Unknown**.

Set LUC_SYS_MODEL_API_KEY and LUCSYS_MODEL_APP_ID outside source control. Cloud SDKs/services and their terms are separate. The full voice launch requires excluded wheeltec_mic_aiui SDK components; text/model and action nodes can be inspected and launched independently. Never give an unvalidated language output unattended motion authority. Chinese runtime prompts are retained because translating them changes model behavior.

## Dependencies and installation

Shared setup: [Quick Start](../../Guides/Quick_Start.md). Select packages for your platform; do not build all platform-specific examples indiscriminately.

Repository-provided dependencies: `interfaces`, `simple_follower_ros2`, `turn_on_wheeltec_robot`.

Declared/build/launch dependencies outside this selection: `ament_copyright`, `ament_flake8`, `ament_index_python`, `ament_pep257`, `cv_bridge`, `geometry_msgs`, `launch`, `launch_ros`, `nav2_msgs`, `python3-netifaces`, `python3-opencv`, `python3-pil`, `python3-psutil`, `python3-pytest`, `python3-requests`, `python3-yaml`, `rclpy`, `sensor_msgs`, `std_msgs`, `std_srvs`, `wheeltec_mic_aiui`. Launch dependencies include optional sensor/platform branches; choose the branch before installing. Resolve official ROS packages through the matching ROS distribution, and obtain board SDKs from their rights holders.

Additional imported Python modules: `PIL`, `ament_index_python`, `cv2`, `cv_bridge`, `dashscope`, `geometry_msgs`, `launch`, `launch_ros`, `nav2_msgs`, `netifaces`, `openai`, `psutil`, `rclpy`, `requests`, `sensor_msgs`, `std_msgs`, `std_srvs`, `tf2_ros`, `yaml`. Not all Python names are ROS package or pip distribution names; `cv2` is OpenCV, `yaml` is PyYAML, `PIL` is Pillow and `serial` is pyserial. Do not install similarly named unverified packages.

After provisioning the dependencies in a reviewed ROS 2 workspace:

```bash
colcon build --symlink-install --packages-up-to largemodel
source install/setup.bash
```

This is an installation recipe, not a claim that a ROS build was performed locally.

## Entry points

- `ros2 run largemodel model_service` — `largemodel.model_service:main`
- `ros2 run largemodel action_service` — `largemodel.action_service:main`
- [launch/largemodel_control.launch.py](launch/largemodel_control.launch.py) — `ros2 launch largemodel largemodel_control.launch.py`; inspect its arguments and prerequisites first.

These commands can start motion, sensors or network clients. First inspect launch choices, command ownership and frames; use controlled testing with the actual robot configuration.

## Interfaces and configuration

The following table traces endpoint construction to the retained source. Expressions are literal source expressions, including dynamically configured names; it is not a runtime-discovered topic list.

| Source | Endpoint construction |
|---|---|
| [largemodel/model_service.py:89](largemodel/model_service.py#L89) | `create_subscription: String, 'actionstatus', self.actionstatus_callback` |
| [largemodel/model_service.py:93](largemodel/model_service.py#L93) | `ActionClient: self, Progress, 'action_service'` |
| [largemodel/model_service.py:95](largemodel/model_service.py#L95) | `create_subscription: String, 'voice_words', self.asr_callback` |
| [largemodel/model_service.py:97](largemodel/model_service.py#L97) | `create_subscription: String, 'seewhat_handle', self.seewhat_callback` |
| [largemodel/model_service.py:101](largemodel/model_service.py#L101) | `create_publisher: String, 'feedback_words', 1` |
| [largemodel/action_service.py:80](largemodel/action_service.py#L80) | `create_publisher: String, 'feedback_words', 1` |
| [largemodel/action_service.py:89](largemodel/action_service.py#L89) | `create_subscription: Position, '/object_tracker/current_position', self.distanceCallback` |
| [largemodel/action_service.py:139](largemodel/action_service.py#L139) | `create_publisher: Twist, self.Speed_topic, 10` |
| [largemodel/action_service.py:141](largemodel/action_service.py#L141) | `ActionServer: self, Progress, 'action_service'` |
| [largemodel/action_service.py:145](largemodel/action_service.py#L145) | `create_publisher: String, 'actionstatus', 3` |
| [largemodel/action_service.py:147](largemodel/action_service.py#L147) | `create_publisher: String, 'seewhat_handle', 1` |
| [largemodel/action_service.py:149](largemodel/action_service.py#L149) | `create_subscription: Int8, 'awake_flag', self.wakeup_callback` |
| [largemodel/action_service.py:156](largemodel/action_service.py#L156) | `create_subscription: Image, self.image_topic, self.image_callback` |
| [largemodel/action_service.py:197](largemodel/action_service.py#L197) | `ActionClient: self, NavigateToPose, 'navigate_to_pose'` |
| [largemodel/action_service.py:511](largemodel/action_service.py#L511) | `create_client: Trigger, '/road_network/load_network'` |
| [largemodel/action_service.py:552](largemodel/action_service.py#L552) | `create_client: Trigger, '/road_network/load_network'` |
| [largemodel/action_service.py:586](largemodel/action_service.py#L586) | `create_publisher: Int16MultiArray, '/road_net_nav_id', 10` |
| [largemodel/action_service.py:597](largemodel/action_service.py#L597) | `create_publisher: Bool, '/cancel_net_nav', 10` |

Configuration files: [config/param.yaml](config/param.yaml), [config/model_config.yaml](config/model_config.yaml), [config/map_mapping.yaml](config/map_mapping.yaml).

Remaining original absolute-path references (review/override or edit a local configuration before use): `largemodel/action_service.py:51`, `largemodel/utils/promot.py:149`. Paths are retained where changing them could alter application behavior; no workstation layout is promised.

Sample maps, calibration, frames, gains, battery thresholds and sensor values are source examples. They have not been tuned for another chassis. Runtime prompts and interface string values retain their original language where translation would change behavior.

## Maintenance and usage

Maintained by LucSys Robotics. See [NOTICE.md](NOTICE.md), the [Software Usage policy](../../../SOFTWARE_USE_POLICY.md) and [technical changes](../../Guides/Preparation_Changes.md). Original third-party licenses and attribution remain applicable. Source availability does not establish hardware compatibility, safety or preinstallation.

## Additional integration limits

The action service includes process control and dispatches named application methods. Its mapping branch invokes external `slam_gmapping`, which is not supplied here because of explicit conflicting third-party terms. Do not treat that branch as available, and do not expose this reference action interface to untrusted clients or unattended model output. No command authorization layer or safety controller was added; the original action/stop behavior is preserved.
