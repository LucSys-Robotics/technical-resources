<a id="lsr550a--resource-links"></a>

<a id="lsr550a-development-resources"></a>

# LSR550A | Technical Resources

[All robot models](https://github.com/LucSys-Robotics/technical-resources/blob/main/01_Products/README.md) · [Development FAQ](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/Compatibility_and_Support/FAQ.md) · [Technical documentation](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/Manuals/README.md)

<a id="product-information--ordering"></a>

## Product Overview

- [LSR550A Mobile Manipulation Robot Platform with Robotic Arm](https://shop.lucsysrobotics.com/products/mobile-robot-arm-platform-lsr550a)

Use the product page to choose the hardware package and ordering options. Match the source target and electrical revision to that configuration before building or connecting hardware.

### Standard battery specification

Confirmed by the LucSys user on 2026-12-07: **24 V, 6000 mAh (6 Ah), LiFePO4**.

This standard battery specification applies to LSR550 2WD, 4WD, ACM (Ackermann), MEC and OMNI across their chassis and sales configurations. The user separately confirmed the same standard battery for LSR550A on the same date.

Endurance varies depending on chassis configuration, payload, onboard electronics and operating conditions. This battery specification does not establish a verified 24 V auxiliary power output, available current for external devices or AGX Orin compatibility. Other robot series do not inherit these specifications.

## 01. Getting Started

- [Development manual](https://github.com/LucSys-Robotics/technical-resources/blob/main/01_Products/LSR550A/Manuals/LSR550A_Development_Manual.pdf)
- [Hardware and system overview](../../03_Shared_Resources/Compatibility_and_Support/Hardware_and_System_Overview.md)
- [Configuration and environment selection](../../03_Shared_Resources/Compatibility_and_Support/Compatibility_Matrix.md)
- [Application Quick Start](../../02_Applications/Guides/Quick_Start.md) — shared reference workflow; confirm the selected package requirements.

<a id="stm32-firmware-source"></a>

## 02. STM32 Firmware

Complete LSR550A V1, V2 and V2.1 chassis projects are available; select the version matching the delivered controller.

[Open the LSR550A STM32 version selector](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/STM32_Firmware/models/LSR550A/README.md) for V1 (2025-12-04), V2 and V2.1 (2026-10-12), source ZIPs and version-specific Keil build instructions. These are LSR550A archives, not substitute LSR550 code. V1 is associated with wired PS2; V2 with multimode USB wireless control. The exact V2/V2.1 hardware-selection conditions still require confirmation.

<a id="ros-2-driver"></a>

## 03. ROS 2 Driver

[Download the ROS 2 Humble driver ZIP](https://github.com/LucSys-Robotics/technical-resources/releases/download/development-source-20261123/lucsys_ros2_humble_20260903.zip) · [Setup and interfaces](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/ROS2_Drivers/chassis-drivers/humble-20260903/README.md)

Includes the chassis driver, message definitions and serial dependency for Ubuntu 22.04 / ROS 2 Humble. Use the controller's matching serial protocol; chassis kinematics and encoder calibration are configured in STM32 firmware.

[Communication protocol](../../03_Shared_Resources/Manuals/LucSys_ROS2_STM32_Communication_Guide.pdf) · [Control and feedback interfaces](../../03_Shared_Resources/Compatibility_and_Support/Control_and_Feedback_Interfaces.md)

## 04. ROS 2 Applications

[Browse shared applications by function](../../02_Applications/README.md) for mapping, localization/navigation, charging, following, paths/GNSS, multi-robot systems and perception/interaction. Each entry links source, dependencies and usage. These are reference development resources; a link from this page does not confirm LSR550A compatibility, factory installation or vehicle validation. Select a matching environment and hardware before integration.

<a id="urdf--mesh-downloads"></a>

## 05. URDF & Simulation

| Configuration | Model source and build / preview instructions | Download |
| --- | --- | --- |
| LSR550A-4WD | [lucsys_lsr550a_4wd_description](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/URDF_and_Mesh/lucsys_lsr550a_4wd_description/README.md) | [ZIP](https://github.com/LucSys-Robotics/technical-resources/releases/download/development-source-20261123/lucsys_lsr550a_4wd_description.zip) |
| LSR550A-MEC | [lucsys_lsr550a_mec_description](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/URDF_and_Mesh/lucsys_lsr550a_mec_description/README.md) | [ZIP](https://github.com/LucSys-Robotics/technical-resources/releases/download/development-source-20261123/lucsys_lsr550a_mec_description.zip) |

These packages provide robot geometry and display launch files. Install the separate ROS 2 driver above for the chassis interface.

The linked display resources are for geometry and RViz preview; no Gazebo or Isaac Sim validation is established by this index.

<a id="manuals--electrical-connections"></a>

## 06. Electrical & Wiring

- [C50C controller electrical reference](https://github.com/LucSys-Robotics/technical-resources/blob/main/01_Products/LSR550A/Electrical/LSR550A_C50C_Controller_Schematic.pdf) (controller schematic; not a complete robotic-arm wiring diagram)
- [Controller schematics and selection](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/Electrical/controllers/README.md)
- [ROS 2 / STM32 communication protocol](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/Manuals/LucSys_ROS2_STM32_Communication_Guide.pdf)

Use drawings for the actual controller and hardware revision. A controller schematic is not a complete as-built robot wiring diagram. Verify directions, encoder feedback and stop behavior during controlled commissioning; software zero velocity is not physical power isolation.

[SHA256 checksums for all source and model ZIPs](https://github.com/LucSys-Robotics/technical-resources/releases/download/development-source-20261123/SHA256SUMS.txt). Public packages are directly downloadable; see the [FAQ](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/Compatibility_and_Support/FAQ.md) for source contents, setup and integration boundaries.

## 07. CAD & Mechanical

[LSR550A robotic-arm STEP model](CAD/LSR550A_Robotic_Arm.step). Check the actual arm configuration and mounting dimensions before mechanical integration.

<a id="shared-deployment-and-development-guidance"></a>

## 08. FAQ & Troubleshooting

[Compatibility matrix](../../03_Shared_Resources/Compatibility_and_Support/Compatibility_Matrix.md) · [Compute deployment](../../03_Shared_Resources/Manuals/compute/README.md) · [Application availability](../../02_Applications/README.md) · [Troubleshooting](../../03_Shared_Resources/Compatibility_and_Support/Hardware_Troubleshooting.md) · [Software use policy](../../SOFTWARE_USE_POLICY.md)

These links reuse shared guidance; application compatibility and factory installation remain configuration-specific.

[Technical FAQ](../../03_Shared_Resources/Compatibility_and_Support/FAQ.md) · [Hardware and chassis troubleshooting](../../03_Shared_Resources/Compatibility_and_Support/Hardware_Troubleshooting.md) · [Technical support](https://shop.lucsysrobotics.com/)

For support, provide the model/configuration, controller and firmware revision, OS/ROS versions, symptom and redacted logs.

Maintained by LucSys Robotics.
