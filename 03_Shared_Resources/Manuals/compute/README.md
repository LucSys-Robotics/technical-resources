# Compute deployment and recovery

Start with the [compatibility matrix](../../Compatibility_and_Support/Compatibility_Matrix.md), then select [Jetson Orin](Jetson_Orin.md) or [Raspberry Pi 5](Raspberry_Pi_5.md). These guides summarize the supplied platform manuals; they are not validated restore images or confirmation of factory-installed applications.

## Before installation

Record module model, carrier manufacturer/revision, storage device, current OS and ROS distribution, firmware, sensor IDs, and installed package versions. Save project data and measured calibration separately from executables. A disk restore can destroy the selected disk's data; identify the target by its actual device identity before using a trusted flashing tool.

Choose a board-supported OS/JetPack release and matching ROS distribution. Obtain the image or installer from its authorized source and compare its supplied checksum. This batch contains deployment manuals and tools but **no complete, verifiable robot system image**. No new image download is offered. An archive called `system.tar` in a speech SDK is not a robot OS image.

For a new installation, install the selected board's supported OS first, then ROS and the public packages using their dependency manifests. Do not copy arbitrary ARM or x86 shared libraries between hosts. Restore only from a versioned image whose board/storage support, provenance, privacy review and recovery procedure are known.

## Acceptance checklist

1. Confirm OS, architecture and ROS distribution inside the environment that runs the nodes; the container and host may differ.
2. Check storage, USB/serial enumeration and permissions before starting motion software.
3. Build only the selected packages and dependencies. Record dependency versions and build logs.
4. Verify one chassis driver, measured TF, odometry and actual sensors before adding applications.
5. Keep the previous working disk/backup until recovery and configuration restoration have been tested.

Use the [existing Humble chassis guide](../../ROS2_Drivers/chassis-drivers/humble-20260903/README.md) rather than importing the whole supplier workspace. A clean OS plus the public driver does not include navigation, cameras, charging, speech or vision SDKs automatically.

## Tools and host drivers

CH340, CH9102 and CP2102 identify different USB–serial devices. Determine the USB device/bridge first; do not install all drivers as a generic repair. Prefer the actual manufacturer's supported package: [WCH](https://www.wch.cn/downloads/CH341SER_EXE.html) or [Silicon Labs](https://www.silabs.com/software-and-tools/usb-to-uart-bridge-vcp-drivers). The WCH link is a CH34x entry, not proof of CH9102 support.

For image writing, use a trusted upstream release such as [balenaEtcher](https://github.com/balena-io/etcher), with its supported platform and integrity guidance. Supplied EXE/APK/flashing utilities are not republished or executed in this update; a filename version is not an integrity or redistribution check. FlyMCU, Bluetooth/USB bootloaders and board-specific utilities still require exact controller/bootloader matching. Do not replace an SWD/serial firmware procedure with a disk-image writer.
