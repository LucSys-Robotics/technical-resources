# wheeltec_mic_msg

Microphone/voice service and message schemas.

## Scope and status

ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903. Package version: `0.0.0`. LucSys model mapping: **Unknown** unless the shared compatibility matrix explicitly confirms it.

`SOURCE_AVAILABLE`, `DOCUMENTED`. Static preparation checks are recorded in the shared validation summary. `BUILD_VERIFIED`, `RUNTIME_VERIFIED`, `HARDWARE_VERIFIED`: **not established**. Factory preinstallation: **Unknown**.

The proprietary microphone SDK, firmware and voice engines are separate and are not distributed here.

## Dependencies and installation

Shared setup: [Quick Start](../../Guides/Quick_Start.md). Select packages for your platform; do not build all platform-specific examples indiscriminately.

Repository-provided dependencies: None identified directly.

Declared/build/launch dependencies outside this selection: `ament_cmake`, `ament_lint_auto`, `ament_lint_common`, `builtin_interfaces`, `rclcpp`, `rosidl_default_generators`, `rosidl_default_runtime`, `std_msgs`. Launch dependencies include optional sensor/platform branches; choose the branch before installing. Resolve official ROS packages through the matching ROS distribution, and obtain board SDKs from their rights holders.

Additional imported Python modules: None. Not all Python names are ROS package or pip distribution names; `cv2` is OpenCV, `yaml` is PyYAML, `PIL` is Pillow and `serial` is pyserial. Do not install similarly named unverified packages.

After provisioning the dependencies in a reviewed ROS 2 workspace:

```bash
colcon build --symlink-install --packages-up-to wheeltec_mic_msg
source install/setup.bash
```

This is an installation recipe, not a claim that a ROS build was performed locally.

## Entry points

This package supplies launch/configuration, interfaces or plugins; there may be no standalone executable.

These commands can start motion, sensors or network clients. First inspect launch choices, command ownership and frames; use controlled testing with the actual robot configuration.

## Interfaces and configuration


Interface definition: [msg/PcmMsg.msg](msg/PcmMsg.msg).

Interface definition: [msg/MotionControl.msg](msg/MotionControl.msg).

Interface definition: [srv/SetAwakeWord.srv](srv/SetAwakeWord.srv).

Interface definition: [srv/GetAudioData.srv](srv/GetAudioData.srv).

Interface definition: [srv/SetBeam.srv](srv/SetBeam.srv).

Interface definition: [srv/GetDeviceType.srv](srv/GetDeviceType.srv).

Interface definition: [srv/GetOfflineResult.srv](srv/GetOfflineResult.srv).

Interface definition: [srv/SetMajorMic.srv](srv/SetMajorMic.srv).

Interface definition: [srv/SwitchMic.srv](srv/SwitchMic.srv).

Sample maps, calibration, frames, gains, battery thresholds and sensor values are source examples. They have not been tuned for another chassis. Runtime prompts and interface string values retain their original language where translation would change behavior.

## Maintenance and usage

Maintained by LucSys Robotics. See [NOTICE.md](NOTICE.md), the [Software Usage policy](../../../SOFTWARE_USE_POLICY.md) and [technical changes](../../Guides/Preparation_Changes.md). Original third-party licenses and attribution remain applicable. Source availability does not establish hardware compatibility, safety or preinstallation.
