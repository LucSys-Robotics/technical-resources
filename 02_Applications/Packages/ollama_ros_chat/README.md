# ollama_ros_chat

OpenAI-compatible ROS topic and service chat clients, with model selection/history settings.

## Scope and status

ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903. Package version: `0.0.0`. LucSys model mapping: **Unknown** unless the shared compatibility matrix explicitly confirms it.

`SOURCE_AVAILABLE`, `DOCUMENTED`. Static preparation checks are recorded in the shared validation summary. `BUILD_VERIFIED`, `RUNTIME_VERIFIED`, `HARDWARE_VERIFIED`: **not established**. Factory preinstallation: **Unknown**.

Requires an independently installed model server and Python openai package. Local placeholder authentication is ollama; use LUCSYS_OLLAMA_API_KEY for authenticated endpoints. Model weights and model usage rights are not supplied.

## Dependencies and installation

Shared setup: [Quick Start](../../Guides/Quick_Start.md). Select packages for your platform; do not build all platform-specific examples indiscriminately.

Repository-provided dependencies: `ollama_ros_msgs`.

Declared/build/launch dependencies outside this selection: `ament_copyright`, `ament_flake8`, `ament_index_python`, `ament_pep257`, `launch`, `launch_ros`, `python3-pytest`, `rclpy`, `std_msgs`, `std_srvs`. Launch dependencies include optional sensor/platform branches; choose the branch before installing. Resolve official ROS packages through the matching ROS distribution, and obtain board SDKs from their rights holders.

Additional imported Python modules: `ament_index_python`, `launch`, `launch_ros`, `openai`, `rclpy`, `std_msgs`, `std_srvs`. Not all Python names are ROS package or pip distribution names; `cv2` is OpenCV, `yaml` is PyYAML, `PIL` is Pillow and `serial` is pyserial. Do not install similarly named unverified packages.

After provisioning the dependencies in a reviewed ROS 2 workspace:

```bash
colcon build --symlink-install --packages-up-to ollama_ros_chat
source install/setup.bash
```

This is an installation recipe, not a claim that a ROS build was performed locally.

## Entry points

- `ros2 run ollama_ros_chat topic_server` — `ollama_ros_chat.ollama_topic_server:main`
- `ros2 run ollama_ros_chat topic_client` — `ollama_ros_chat.ollama_topic_client:main`
- `ros2 run ollama_ros_chat chat_service` — `ollama_ros_chat.ollama_service:main`
- `ros2 run ollama_ros_chat chat_client` — `ollama_ros_chat.ollama_client:main`
- [launch/ollama_ros_chat.launch.py](launch/ollama_ros_chat.launch.py) — `ros2 launch ollama_ros_chat ollama_ros_chat.launch.py`; inspect its arguments and prerequisites first.

These commands can start motion, sensors or network clients. First inspect launch choices, command ownership and frames; use controlled testing with the actual robot configuration.

## Interfaces and configuration

The following table traces endpoint construction to the retained source. Expressions are literal source expressions, including dynamically configured names; it is not a runtime-discovered topic list.

| Source | Endpoint construction |
|---|---|
| [ollama_ros_chat/ollama_client.py:16](ollama_ros_chat/ollama_client.py#L16) | `create_client: Chat, 'chat_service'` |
| [ollama_ros_chat/ollama_topic_client.py:14](ollama_ros_chat/ollama_topic_client.py#L14) | `create_publisher: String, 'chat_message', 10` |
| [ollama_ros_chat/ollama_topic_client.py:19](ollama_ros_chat/ollama_topic_client.py#L19) | `create_subscription: String, 'chat_response', self.response_callback` |
| [ollama_ros_chat/ollama_service.py:18](ollama_ros_chat/ollama_service.py#L18) | `create_service: Chat, 'chat_service', self.handle_chat_request` |
| [ollama_ros_chat/ollama_topic_server.py:18](ollama_ros_chat/ollama_topic_server.py#L18) | `create_publisher: String, 'chat_response', 10` |
| [ollama_ros_chat/ollama_topic_server.py:19](ollama_ros_chat/ollama_topic_server.py#L19) | `create_subscription: String, 'chat_message', self.message_callback` |

Configuration files: [config/ollama_params.yaml](config/ollama_params.yaml).

Sample maps, calibration, frames, gains, battery thresholds and sensor values are source examples. They have not been tuned for another chassis. Runtime prompts and interface string values retain their original language where translation would change behavior.

## Maintenance and usage

Maintained by LucSys Robotics. See [NOTICE.md](NOTICE.md), the [Software Usage policy](../../../SOFTWARE_USE_POLICY.md) and [technical changes](../../Guides/Preparation_Changes.md). Original third-party licenses and attribution remain applicable. Source availability does not establish hardware compatibility, safety or preinstallation.
