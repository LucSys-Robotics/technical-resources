# Perception, speech and interaction resources

This is an independent guide to inspected source families, not a bundled perception SDK. Model weights, proprietary libraries, external service accounts and platform runtimes have separate rights and hardware requirements. Source presence does not establish accuracy, latency, preinstallation or customer-ready behavior.

| Family | Actual resources and dependencies | Availability / integration boundary |
|---|---|---|
| Object detection | `ultralytics_ros2`, model runtime and weights | Wrapper license does not settle Ultralytics or weight licensing; no weights included |
| Body tracking | bodyreader and proprietary SDK libraries | Match SDK architecture, depth camera and redistribution rights |
| X5 TROS perception | `body_tracking`, `gesture_control`, `hand_landmarks_mediapipe`, `hobot_falldown_detection`, `mono_edgesam`, `palm_detection_mediapipe`, `wheeltec_bodymsg`, `wheeltec_bodyreader` | X5/TROS-specific dependencies; not generic Orin/Pi packages |
| KCF/visual examples | `wheeltec_robot_kcf` and camera input | Track initialization/loss behavior separate from identity recognition |
| Offline microphone/TTS | Audio front end, offline libraries and voice resources | Microphone hardware, audio routing and library/voice rights must match |
| AIUI / online language models | SDK and external services | Account/network/privacy dependencies; no credentials supplied |
| LLM/Ollama / multimodal examples | `largemodel`, Ollama and model dependencies | LLM/Ollama wrappers and interfaces included; credentials externalized. Independent models/SDKs remain external |
| Joystick/keyboard and jetracer | Input devices and platform-specific motion integration | Verify one command owner and exact hardware/software stack |

## Bring-up sequence for an authorized installation

Start with the sensor or audio stream alone. Confirm device identity, input format, topic and timestamps. Then load a supported runtime/model with its documented version and license. Verify inference/recognition output without coupling it to motion. Only after that, review the application interface and validate motion or interaction on the matched configuration.

No generic launch command is provided for held SDK/model combinations: the required runnable dependency set is not confirmed for a public distribution. Use the exact package's manifest, entry point and configuration in the lawfully supplied workspace. Do not install an ARM32/x86 shared library into an AArch64 environment merely to satisfy a filename.

## Troubleshooting and rights

For import or shared-library failures, check architecture and runtime/accelerator ABI. For no detections or speech, check the actual input stream and model/voice file before tuning behavior. For cloud errors, establish service availability and your own authorized account without sharing tokens in logs. Cloud integrations require your own credentials through the documented environment variables or configuration. Keep credentials out of source control and logs; authentication and service operation have not been runtime-verified.

A detector, body tracker or gesture example does not prove biometric identity tracking. A speech command example does not certify reliable robot control in noise. Evaluate accuracy, false triggers, data handling and loss-of-input behavior separately. Check [Ultralytics licensing guidance](https://docs.ultralytics.com/help/FAQ/) and each component's own license before commercial use or redistribution; the [LucSys policy](../../SOFTWARE_USE_POLICY.md) cannot grant third-party rights.

## Included source entry points

[ultralytics_ros2](../Packages/ultralytics_ros2/README.md), [wheeltec_bodyreader](../Packages/wheeltec_bodyreader/README.md), [wheeltec_bodymsg](../Packages/wheeltec_bodymsg/README.md), [largemodel](../Packages/largemodel/README.md), [ollama_ros_chat](../Packages/ollama_ros_chat/README.md), [ollama_ros_msgs](../Packages/ollama_ros_msgs/README.md), [wheeltec_jetracer](../Packages/wheeltec_jetracer/README.md). See each package for exact environment, dependencies and unverified deployment conditions.
