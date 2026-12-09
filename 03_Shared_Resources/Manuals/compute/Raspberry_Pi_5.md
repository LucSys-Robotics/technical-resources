# Raspberry Pi 5 environments

The Pi 5 reference workspace targets ROS 2 Humble. ROS 1 Melodic and ROS 2 Humble require separate environments. Verify the host OS and image digest for the installed system; factory installation is configuration-specific.

## Fresh system

Use [Raspberry Pi's official documentation](https://www.raspberrypi.com/documentation/) for the board, boot media and supported OS. Select a ROS-compatible environment explicitly. Install the [public Humble chassis packages](../../ROS2_Drivers/chassis-drivers/humble-20260903/README.md) with their dependencies; using Pi hardware does not make a Jetson-compiled library compatible.

<a id="existing-supplier-container-image"></a>

## Existing container environment

The guide's `ros1_start`, `ros1`, `ros1_stop`, `ros1_restart` and corresponding `ros2_start`, `ros2`, `ros2_stop`, `ros2_restart` are **image-specific aliases**, not standard Docker commands. Use them only after inspecting their definitions in the trusted installed system. Their names do not prove that a container or image exists on a fresh machine. No image or alias script is distributed with this update.

The documented workspace `/home/wheeltec/wheeltec_ros2` is an image-specific path. Use the real workspace path in your environment. Confirm the active ROS distribution before sourcing or building; do not source ROS1 and ROS2 overlays together. Check that maps/configuration changes persist across container replacement, and confirm serial/camera access inside the container as well as on the host.

## Validation and recovery

Record the host OS, container image ID/digest, architecture, mounted data directories and device access policy before making changes. Back up maps and calibration separately. Build selected packages, check feedback with motors safely restrained, then validate sensors and application behavior. A container starting successfully is not a chassis or navigation test.

For recovery, use a complete authorized image with a verified checksum and exact board/storage instructions. None was available in this batch. Preserve the working storage until the replacement has passed boot, device, feedback and recovery checks.
