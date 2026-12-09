<a id="lsr3-tracked--resource-links"></a>

# LSR3 Tracked | Technical Resources

[All products](../README.md) · [Technical resource home](../../README.md)

Maintained by LucSys Robotics.

## Product Overview

LSR3 Tracked is a tracked robot platform with Standard and Premium mechanical configurations. This collection covers assembly, electrical interfaces, embedded development and basic STM32 learning examples. Check the ordered configuration and controller revision before using a drawing or firmware project; not every controller or sensor function applies to every kit.

### Standard and Premium Configurations

| Configuration | Mechanical arrangement | Assembly Manuals | 3D CAD Models (STEP) |
| --- | --- | --- | --- |
| Standard | Rigid tracked chassis | [Standard Assembly Manual](mechanical/Standard_Assembly_Manual.pdf) | [Standard STEP](mechanical/cad-models/LSR3_Tracked_Standard.stp) |
| Premium | Spring-supported suspension links and multiple idlers | [Premium Assembly Manual](mechanical/Premium_Assembly_Manual.pdf) | [Premium STEP](mechanical/cad-models/LSR3_Tracked_Premium.stp) |

[CAD model scope and integration notes](mechanical/cad-models/README.md). Confirm dimensions, mounting points and clearances against your configuration before fabrication.

<a id="technical-resource-directory"></a>

## 01. Getting Started

| Resource | Open or download |
|---|---|
| User Guide | [LSR3 Tracked User Guide (PDF)](docs/LSR3_Tracked_User_Guide.pdf) |
| Quick Start Guide | [Setup and operating modes](docs/Quick_Start.md) |

[Product configuration and ordering](https://shop.lucsysrobotics.com/products/lsr3-series-tracked-robot-chassis). Match the delivered controller and mechanical arrangement to the resources below.

## 02. STM32 Firmware

| Resource | Open or download |
|---|---|
| STM32 Firmware Source Code | [Vehicle firmware and Keil programming guide](firmware/README.md) |
| Serial Communication Protocol | [Command reference](docs/Serial_Protocol.md) |
| STM32 Development Tutorials | [UART, PWM, Encoder and Timer examples](tutorials/STM32-Basics) |

The STM32 development tutorials are basic peripheral examples, not complete vehicle control firmware. Check their device, clock and GPIO configuration before use; do not flash them to the vehicle without adaptation.

## 06. Electrical & Wiring

| Resource | Open or download |
|---|---|
| Hardware Interface Guide | [Interfaces and integration notes](hardware/Hardware_Interface_Guide.md) |
| Hardware Schematics | [Chassis mainboard](hardware/Chassis_Mainboard_Schematic.pdf), [STM32 controller](hardware/STM32_Controller_Schematic.pdf), [A4950 motor driver](hardware/A4950_Motor_Driver_Schematic.pdf), [power supply module](hardware/Power_Supply_Module_Schematic.pdf), [battery voltage monitoring](hardware/Battery_Voltage_Monitoring.pdf) |

## 07. CAD & Mechanical

[Standard/Premium assembly and STEP downloads](README.md#standard-and-premium-configurations) · [CAD model scope and integration notes](mechanical/cad-models/README.md). These mechanical files are not a verified ROS simulation package.

## 08. FAQ & Troubleshooting

| Resource | Open or download |
|---|---|
| Frequently Asked Questions | [Technical FAQ](docs/FAQ.md) |
| Software and Development Tools | [Official tools and datasheets](support/Tool_and_Datasheet_Links.md) |

## Development Status and Third-Party Notices

Reference firmware and circuits apply to the documented hardware revision. Static file and project-path checks do not establish a successful Keil build or vehicle validation. Confirm compatibility and use safe bench-test procedures before operating hardware. Independent library terms and copyright notices remain applicable; see [third-party notices](../../THIRD_PARTY_NOTICES.md).

## Product Purchase and Technical Support

Visit the [LucSys Robotics Online Shop](https://shop.lucsysrobotics.com/) for current configurations, availability, included hardware and technical support. Include your order configuration, controller revision, firmware version and a concise problem description when requesting support.
