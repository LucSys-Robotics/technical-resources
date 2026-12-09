<a id="lsv550--resource-links"></a>

<a id="lsv550-development-resources"></a>

# LSV550 | Technical Resources

[All robot models](https://github.com/LucSys-Robotics/technical-resources/blob/main/01_Products/README.md) · [Development FAQ](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/Compatibility_and_Support/FAQ.md) · [Technical documentation](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/Manuals/README.md)

<a id="product-information--ordering"></a>

## Product Overview

- [LSV550 Educational ROS Robot Platform | 4WD, Mecanum & Ackermann](https://shop.lucsysrobotics.com/products/desktop-educational-robots-lsv550)

Use the product page to choose the hardware package and ordering options. Match the source target and electrical revision to that configuration before building or connecting hardware.

## 01. Getting Started

- [Development manual](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/Manuals/LucSys_LSE550_LSV550_STM32_Chassis_Development_Manual.pdf)
- [Hardware and system overview](../../03_Shared_Resources/Compatibility_and_Support/Hardware_and_System_Overview.md)
- [Configuration and environment selection](../../03_Shared_Resources/Compatibility_and_Support/Compatibility_Matrix.md)
- [Application Quick Start](../../02_Applications/Guides/Quick_Start.md) — shared reference workflow; confirm the selected package requirements.

<a id="stm32-firmware-source"></a>

## 02. STM32 Firmware

Available source: C30D 2.0 GMR / 2026-09-21.

| Resource | Link |
| --- | --- |
| STM32 source | [Browse project](https://github.com/LucSys-Robotics/technical-resources/tree/main/03_Shared_Resources/STM32_Firmware/controllers/C30D/v2-gmr-20260921) |
| STM32 download | [ZIP](https://github.com/LucSys-Robotics/technical-resources/releases/download/development-source-20261123/lucsys_c30d_v2_gmr_20260921.zip) |
| Compiler, target selection and flashing instructions | [Project guide](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/STM32_Firmware/controllers/C30D/v2-gmr-20260921/README.md#build-and-flash) |

This reference is for the C30D 2.0 GMR encoder branch. Do not substitute it for a Hall-encoder or other controller variant.

The selected project uses Keil MDK / ARM Compiler 5.06 update 7. Use the source project to build for the selected hardware.

<a id="ros-2-driver"></a>

## 03. ROS 2 Driver

[Download the ROS 2 Humble driver ZIP](https://github.com/LucSys-Robotics/technical-resources/releases/download/development-source-20261123/lucsys_ros2_humble_20260903.zip) · [Setup and interfaces](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/ROS2_Drivers/chassis-drivers/humble-20260903/README.md)

Includes the chassis driver, message definitions and serial dependency for Ubuntu 22.04 / ROS 2 Humble. Use the controller's matching serial protocol; chassis kinematics and encoder calibration are configured in STM32 firmware.

[Communication protocol](../../03_Shared_Resources/Manuals/LucSys_ROS2_STM32_Communication_Guide.pdf) · [Control and feedback interfaces](../../03_Shared_Resources/Compatibility_and_Support/Control_and_Feedback_Interfaces.md)

## 04. ROS 2 Applications

[Browse shared applications by function](../../02_Applications/README.md) for mapping, localization/navigation, charging, following, paths/GNSS, multi-robot systems and perception/interaction. Each entry links source, dependencies and usage. These are reference development resources; a link from this page does not confirm LSV550 compatibility, factory installation or vehicle validation. Select a matching environment and hardware before integration.

<a id="urdf--mesh-downloads"></a>

## 05. URDF & Simulation

| Configuration | Model source and build / preview instructions | Download |
| --- | --- | --- |
| LSV550 | [lucsys_lsv550_description](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/URDF_and_Mesh/lucsys_lsv550_description/README.md) | [ZIP](https://github.com/LucSys-Robotics/technical-resources/releases/download/development-source-20261123/lucsys_lsv550_description.zip) |

These packages provide robot geometry and display launch files. Install the separate ROS 2 driver above for the chassis interface.

The linked display resources are for geometry and RViz preview; no Gazebo or Isaac Sim validation is established by this index.

<a id="manuals--electrical-connections"></a>

## 06. Electrical & Wiring

- [Electrical connection and revision references](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/Manuals/LSE550-LSV550/README.md)
- [Controller schematics and selection](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/Electrical/controllers/README.md)
- [ROS 2 / STM32 communication protocol](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/Manuals/LucSys_ROS2_STM32_Communication_Guide.pdf)

Use drawings for the actual controller and hardware revision. A controller schematic is not a complete as-built robot wiring diagram. Verify directions, encoder feedback and stop behavior during controlled commissioning; software zero velocity is not physical power isolation.

[SHA256 checksums for all source and model ZIPs](https://github.com/LucSys-Robotics/technical-resources/releases/download/development-source-20261123/SHA256SUMS.txt). Public packages are directly downloadable; see the [FAQ](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/Compatibility_and_Support/FAQ.md) for source contents, setup and integration boundaries.

<a id="shared-deployment-and-development-guidance"></a>

## 08. FAQ & Troubleshooting

[Compatibility matrix](../../03_Shared_Resources/Compatibility_and_Support/Compatibility_Matrix.md) · [Compute deployment](../../03_Shared_Resources/Manuals/compute/README.md) · [Application availability](../../02_Applications/README.md) · [Troubleshooting](../../03_Shared_Resources/Compatibility_and_Support/Hardware_Troubleshooting.md) · [Software use policy](../../SOFTWARE_USE_POLICY.md)

These links reuse shared guidance; application compatibility and factory installation remain configuration-specific.

[Technical FAQ](../../03_Shared_Resources/Compatibility_and_Support/FAQ.md) · [Hardware and chassis troubleshooting](../../03_Shared_Resources/Compatibility_and_Support/Hardware_Troubleshooting.md) · [Technical support](https://shop.lucsysrobotics.com/)

For support, provide the model/configuration, controller and firmware revision, OS/ROS versions, symptom and redacted logs.

Maintained by LucSys Robotics.
