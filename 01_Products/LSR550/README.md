<a id="lsr550--resource-links"></a>

<a id="lsr550-development-resources"></a>

# LSR550 | Technical Resources

[All robot models](https://github.com/LucSys-Robotics/technical-resources/blob/main/01_Products/README.md) · [Development FAQ](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/Compatibility_and_Support/FAQ.md) · [Technical documentation](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/Manuals/README.md)

<a id="product-information--ordering"></a>

## Product Overview

- [LSR550 2WD Differential-Drive ROS Research Robot Platform](https://shop.lucsysrobotics.com/products/lsr550-2wd-ros-research-robot-platform)
- [LSR550 Omni-Wheel ROS Research Robot Platform](https://shop.lucsysrobotics.com/products/lsr550-omni-ros-research-robot-platform)
- [LSR550 4WD ROS Research Robot Platform](https://shop.lucsysrobotics.com/products/lsr550-4wd-ros-research-robot-platform)
- [LSR550 Ackermann ROS 2 UGV Research Platform](https://shop.lucsysrobotics.com/products/lsr550-ackermann-ros2-ugv)
- [LSR550 MEC Mecanum ROS 2 Research Robot Platform](https://shop.lucsysrobotics.com/products/ros-research-robot-r550mecanum-wheel)

See the product page for specifications, package contents and ordering. Match the source target and electrical revision to that configuration before building or connecting hardware.

<a id="standard-battery-specification"></a>

For battery specifications and available configurations, see the linked product page. Before powering external devices, verify the actual auxiliary output voltage, current rating and connector pinout; battery voltage alone does not establish an auxiliary supply or compute-module compatibility.

## 01. Getting Started

- [Development manual](https://github.com/LucSys-Robotics/technical-resources/blob/main/01_Products/LSR550/Manuals/LucSys_LSR550_STM32_Chassis_Development_Manual.pdf)
- [Hardware and system overview](../../03_Shared_Resources/Compatibility_and_Support/Hardware_and_System_Overview.md)
- [Configuration and environment selection](../../03_Shared_Resources/Compatibility_and_Support/Compatibility_Matrix.md)
- [Application Quick Start](../../02_Applications/Guides/Quick_Start.md) — shared reference workflow; confirm the selected package requirements.

<a id="stm32-firmware-source"></a>

## 02. STM32 Firmware

Available source: C50C / 2026-11-04.

| Resource | Link |
| --- | --- |
| STM32 source | [Browse project](https://github.com/LucSys-Robotics/technical-resources/tree/main/03_Shared_Resources/STM32_Firmware/controllers/C50C/20261104) |
| STM32 download | [ZIP](https://github.com/LucSys-Robotics/technical-resources/releases/download/development-source-20261123/lucsys_c50c_20261104.zip) |
| Compiler, target selection and flashing instructions | [Project guide](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/STM32_Firmware/controllers/C50C/20261104/README.md#build-and-flash) |

Select the matching controller target, motor/encoder configuration and hardware revision. This family reference does not confirm every suspension/package combination and does not automatically apply to LSR550A.

The selected project uses Keil MDK / ARM Compiler 5.06 update 7. Use the source project to build for the selected hardware.

<a id="ros-2-driver"></a>

## 03. ROS 2 Driver

[Download the ROS 2 Humble driver ZIP](https://github.com/LucSys-Robotics/technical-resources/releases/download/development-source-20261123/lucsys_ros2_humble_20260903.zip) · [Setup and interfaces](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/ROS2_Drivers/chassis-drivers/humble-20260903/README.md)

Includes the chassis driver, message definitions and serial dependency for Ubuntu 22.04 / ROS 2 Humble. Use the controller's matching serial protocol; chassis kinematics and encoder calibration are configured in STM32 firmware.

[Communication protocol](../../03_Shared_Resources/Manuals/LucSys_ROS2_STM32_Communication_Guide.pdf) · [Control and feedback interfaces](../../03_Shared_Resources/Compatibility_and_Support/Control_and_Feedback_Interfaces.md)

## 04. ROS 2 Applications

[Browse shared applications by function](../../02_Applications/README.md) for mapping, localization/navigation, charging, following, paths/GNSS, multi-robot systems and perception/interaction. Each entry links source, dependencies and usage. These are reference development resources; a link from this page does not confirm LSR550 compatibility, factory installation or vehicle validation. Select a matching environment and hardware before integration.

<a id="urdf--mesh-downloads"></a>

## 05. URDF & Simulation

| Configuration | Model source and build / preview instructions | Download |
| --- | --- | --- |
| LSR550-2WD | [lucsys_lsr550_2wd_description](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/URDF_and_Mesh/lucsys_lsr550_2wd_description/README.md) | [ZIP](https://github.com/LucSys-Robotics/technical-resources/releases/download/development-source-20261123/lucsys_lsr550_2wd_description.zip) |
| LSR550-4WD-Premium Independent Suspension | [lucsys_lsr550_4wd_premium_independent_suspension_description](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/URDF_and_Mesh/lucsys_lsr550_4wd_premium_independent_suspension_description/README.md) | [ZIP](https://github.com/LucSys-Robotics/technical-resources/releases/download/development-source-20261123/lucsys_lsr550_4wd_premium_independent_suspension_description.zip) |
| LSR550-4WD-Premium Oscillating Axle Suspension | [lucsys_lsr550_4wd_premium_oscillating_axle_suspension_description](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/URDF_and_Mesh/lucsys_lsr550_4wd_premium_oscillating_axle_suspension_description/README.md) | [ZIP](https://github.com/LucSys-Robotics/technical-resources/releases/download/development-source-20261123/lucsys_lsr550_4wd_premium_oscillating_axle_suspension_description.zip) |
| LSR550-AKM-Flagship Independent Suspension | [lucsys_lsr550_akm_flagship_independent_suspension_description](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/URDF_and_Mesh/lucsys_lsr550_akm_flagship_independent_suspension_description/README.md) | [ZIP](https://github.com/LucSys-Robotics/technical-resources/releases/download/development-source-20261123/lucsys_lsr550_akm_flagship_independent_suspension_description.zip) |
| LSR550-AKM-Premium Oscillating Axle Suspension | [lucsys_lsr550_akm_premium_oscillating_axle_suspension_description](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/URDF_and_Mesh/lucsys_lsr550_akm_premium_oscillating_axle_suspension_description/README.md) | [ZIP](https://github.com/LucSys-Robotics/technical-resources/releases/download/development-source-20261123/lucsys_lsr550_akm_premium_oscillating_axle_suspension_description.zip) |
| LSR550-AKM-Ultimate Oscillating Axle Suspension | [lucsys_lsr550_akm_ultimate_oscillating_axle_suspension_description](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/URDF_and_Mesh/lucsys_lsr550_akm_ultimate_oscillating_axle_suspension_description/README.md) | [ZIP](https://github.com/LucSys-Robotics/technical-resources/releases/download/development-source-20261123/lucsys_lsr550_akm_ultimate_oscillating_axle_suspension_description.zip) |
| LSR550-MEC-Flagship Independent Suspension | [lucsys_lsr550_mec_flagship_independent_suspension_description](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/URDF_and_Mesh/lucsys_lsr550_mec_flagship_independent_suspension_description/README.md) | [ZIP](https://github.com/LucSys-Robotics/technical-resources/releases/download/development-source-20261123/lucsys_lsr550_mec_flagship_independent_suspension_description.zip) |
| LSR550-MEC-Premium Independent Suspension | [lucsys_lsr550_mec_premium_independent_suspension_description](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/URDF_and_Mesh/lucsys_lsr550_mec_premium_independent_suspension_description/README.md) | [ZIP](https://github.com/LucSys-Robotics/technical-resources/releases/download/development-source-20261123/lucsys_lsr550_mec_premium_independent_suspension_description.zip) |
| LSR550-MEC-Premium Oscillating Axle Suspension | [lucsys_lsr550_mec_premium_oscillating_axle_suspension_description](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/URDF_and_Mesh/lucsys_lsr550_mec_premium_oscillating_axle_suspension_description/README.md) | [ZIP](https://github.com/LucSys-Robotics/technical-resources/releases/download/development-source-20261123/lucsys_lsr550_mec_premium_oscillating_axle_suspension_description.zip) |
| LSR550-MEC-Ultimate Oscillating Axle Suspension | [lucsys_lsr550_mec_ultimate_oscillating_axle_suspension_description](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/URDF_and_Mesh/lucsys_lsr550_mec_ultimate_oscillating_axle_suspension_description/README.md) | [ZIP](https://github.com/LucSys-Robotics/technical-resources/releases/download/development-source-20261123/lucsys_lsr550_mec_ultimate_oscillating_axle_suspension_description.zip) |
| LSR550-Omni-Premium | [lucsys_lsr550_omni_premium_description](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/URDF_and_Mesh/lucsys_lsr550_omni_premium_description/README.md) | [ZIP](https://github.com/LucSys-Robotics/technical-resources/releases/download/development-source-20261123/lucsys_lsr550_omni_premium_description.zip) |
| LSR550-Omni-Ultimate | [lucsys_lsr550_omni_ultimate_description](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/URDF_and_Mesh/lucsys_lsr550_omni_ultimate_description/README.md) | [ZIP](https://github.com/LucSys-Robotics/technical-resources/releases/download/development-source-20261123/lucsys_lsr550_omni_ultimate_description.zip) |

These packages provide robot geometry and display launch files. Install the separate ROS 2 driver above for the chassis interface.

The linked display resources are for geometry and RViz preview; no Gazebo or Isaac Sim validation is established by this index.

<a id="manuals--electrical-connections"></a>

## 06. Electrical & Wiring

- [Electrical connection and revision references](https://github.com/LucSys-Robotics/technical-resources/blob/main/01_Products/LSR550/Manuals/README.md)
- [Controller schematics and selection](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/Electrical/controllers/README.md)
- [ROS 2 / STM32 communication protocol](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/Manuals/LucSys_ROS2_STM32_Communication_Guide.pdf)

Use drawings for the actual controller and hardware revision. A controller schematic is not a complete as-built robot wiring diagram. Verify directions, encoder feedback and stop behavior during controlled commissioning; software zero velocity is not physical power isolation.

[SHA256 checksums for all source and model ZIPs](https://github.com/LucSys-Robotics/technical-resources/releases/download/development-source-20261123/SHA256SUMS.txt). Public packages are directly downloadable; see the [FAQ](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/Compatibility_and_Support/FAQ.md) for source contents, setup and integration boundaries.

## 07. CAD & Mechanical

[Shock absorber STEP download](https://github.com/LucSys-Robotics/technical-resources/raw/refs/heads/main/01_Products/LSR550/CAD/Mechanical_Components/Shock_Absorber_Reference.step) · [Model scope and integration notes](CAD/Mechanical_Components/README.md). Reference geometry for mounting assessment; exact fitment to the 4WD Premium Independent Suspension configuration is unverified. No spring-grade or other-configuration compatibility is implied.

<a id="shared-deployment-and-development-guidance"></a>

## 08. FAQ & Troubleshooting

[Compatibility matrix](../../03_Shared_Resources/Compatibility_and_Support/Compatibility_Matrix.md) · [Compute deployment](../../03_Shared_Resources/Manuals/compute/README.md) · [Application availability](../../02_Applications/README.md) · [Troubleshooting](../../03_Shared_Resources/Compatibility_and_Support/Hardware_Troubleshooting.md) · [Software use policy](../../SOFTWARE_USE_POLICY.md)

These links reuse shared guidance; application compatibility and factory installation remain configuration-specific.

For **4WD Premium Oscillating Axle Suspension / PRO / Jetson Orin Nano Super 8GB**, see the shared FAQ for [included equipment](../../03_Shared_Resources/Compatibility_and_Support/FAQ.md#lsr550-4wd-pro-equipment), [camera upgrade](../../03_Shared_Resources/Compatibility_and_Support/FAQ.md#lsr550-depth-camera), [automatic charging](../../03_Shared_Resources/Compatibility_and_Support/FAQ.md#lsr550-automatic-charging), [stop controls](../../03_Shared_Resources/Compatibility_and_Support/FAQ.md#lsr550-estop-speed), [communication loss](../../03_Shared_Resources/Compatibility_and_Support/FAQ.md#lsr550-communication-loss), [battery feedback](../../03_Shared_Resources/Compatibility_and_Support/FAQ.md#lsr550-voltage-current), [SOC display](../../03_Shared_Resources/Compatibility_and_Support/FAQ.md#lsr550-soc-display), [diagnostics](../../03_Shared_Resources/Compatibility_and_Support/FAQ.md#lsr550-diagnostics), [UN38.3 scope](../../03_Shared_Resources/Compatibility_and_Support/FAQ.md#lsr550-battery-un38) and [arm integration / payload](../../03_Shared_Resources/Compatibility_and_Support/FAQ.md#lsr550-arm-payload). This configuration is distinct from 4WD independent suspension, Ackermann and 2WD.

Also see the [PRO / Ultra standalone-IMU rules](../../03_Shared_Resources/Compatibility_and_Support/FAQ.md#lsr550-pro-ultra-imu), [standard LSR550 environmental limits](../../03_Shared_Resources/Compatibility_and_Support/FAQ.md#lsr550-weather-protection) and [dry-terrain assessment](../../03_Shared_Resources/Compatibility_and_Support/FAQ.md#lsr550-dry-terrain).

[Technical FAQ](../../03_Shared_Resources/Compatibility_and_Support/FAQ.md) · [Hardware and chassis troubleshooting](../../03_Shared_Resources/Compatibility_and_Support/Hardware_Troubleshooting.md) · [Technical support](https://shop.lucsysrobotics.com/)

For support, provide the model/configuration, controller and firmware revision, OS/ROS versions, symptom and redacted logs.

Maintained by LucSys Robotics.
