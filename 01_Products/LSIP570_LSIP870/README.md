# Inverted Pendulum Development Platform

Development resources for the **LSIP570 single-stage linear and rotary pendulums**, with mechanical reference views for the **LSIP870 double-stage linear pendulum**. We provide STM32 projects, control theory, offline simulation models and hardware documentation for teaching and control-system development.

[View Product](https://shop.lucsysrobotics.com/products/2nd-stage-linear-1st-stage-linear) · [Linear Quick Start](01_Getting_Started/Linear_Quick_Start.pdf) · [Rotary Quick Start](01_Getting_Started/Rotary_Quick_Start.pdf) · [Download Development Package](https://github.com/LucSys-Robotics/technical-resources/releases/download/pendulum-development-v1.0.0/LucSys_LSIP570_LSIP870_Development_Package.zip)

## Model and firmware selection

| Model / configuration | Motion / stages | Controller | Resources in this package | Firmware compatibility |
|---|---|---|---|---|
| LSIP570 Linear – STM32 | Linear / single-stage | STM32F103C8T6; C03C documentation | Quick start, hardware, firmware projects, LQR and simulation | Select the matching 20:1, 30:1 or GMR angle-sensor project; confirm the actual board and sensors |
| LSIP570 Rotary – STM32 | Rotary / single-stage | STM32F103C8T6; C03C documentation | Rotary quick start, firmware projects and LQR | Rotary projects only; confirm the hardware revision |
| LSIP570 Linear / Rotary – Mechanical | Corresponding single-stage mechanism | No controller implied by mechanical option | Mechanical views and development references | Electronics and matching controller must be selected separately |
| LSIP870 Double Linear – STM32 | Linear / double-stage | STM32F103RCT6 on the product configuration | Mechanical reference view | No LSIP870-specific firmware, pinout or operating guide is included; the F103C8 projects are not established as compatible |

The GMR firmware folder uses a **PWM pendulum-angle sensor**. This is a different role from the **500-line A/B GMR motor encoder** listed for LSIP870. A matching sensor name alone does not establish compatibility. Single-stage code must not be flashed as double-stage firmware.

## Quick start

1. Identify the model, controller revision, motor gear ratio and angle sensor on your unit.
2. Read the matching [linear](01_Getting_Started/Linear_Quick_Start.pdf) or [rotary](01_Getting_Started/Rotary_Quick_Start.pdf) guide for the single-stage platform.
3. Check the [pin assignments](03_Hardware/Pin_Assignments.pdf) and [hardware revision notes](03_Hardware/README.md) before wiring. Keep the pendulum travel area clear and power isolation within reach.
4. Select one project using the [firmware selector and build instructions](04_Firmware_and_Source_Code/README.md). Keep its entire directory together.
5. Follow the [software setup and programming guide](06_Software_and_Drivers/README.md).

## Documentation and downloads

| Resource | Description | Applicable configuration | Open |
|---|---|---|---|
| Linear quick start | Setup, controls and first operation | LSIP570 single-stage linear; check revision | [PDF](01_Getting_Started/Linear_Quick_Start.pdf) |
| Rotary quick start | Setup and first operation | LSIP570 single-stage rotary; check revision | [PDF](01_Getting_Started/Rotary_Quick_Start.pdf) |
| Development manual | STM32 interfaces, control and programming | Documented F103C8 single-stage hardware | [PDF](02_Development_Manual/Pendulum_Development_Manual.pdf) |
| Controller schematic | C03C circuitry | Matching C03C revision | [PDF](03_Hardware/Schematics/C03C_Controller_Schematic.pdf) |
| Baseboard schematic | Motor-drive circuitry | Matching baseboard revision | [PDF](03_Hardware/Schematics/Baseboard_Schematic.pdf) |
| Pin assignments | Wiring reference | Documented controller / baseboard | [PDF](03_Hardware/Pin_Assignments.pdf) |
| STM32 source and HEX | 16 Keil projects and one CubeIDE project | Version-specific single-stage and downward-stabilization examples | [Selector](04_Firmware_and_Source_Code/README.md) |
| Linear swing-up and LQR | Energy-based swing-up and LQR theory | Single-stage linear | [PDF](05_Control_Algorithms/Linear_Swing_Up_and_LQR.pdf) |
| Rotary LQR | Stabilization theory | Single-stage rotary | [PDF](05_Control_Algorithms/Rotary_LQR_Stabilization.pdf) |
| MATLAB / Simulink | Offline analysis and simulation | Single-stage linear models | [Guide](05_Control_Algorithms/MATLAB/README.md) |
| Software and drivers | Serial monitoring, programming and driver setup | Matching Windows tools and interfaces | [Guide](06_Software_and_Drivers/README.md) |
| Mechanical views | Reference illustrations | LSIP570 linear / rotary and LSIP870 linear | [Views](07_Mechanical_Files/README.md) |

## Development environment and verification

Use Keil MDK with the ARM Compiler 5 version recorded in the selected project, or STM32CubeIDE for the GMR HAL project. MATLAB model requirements are listed in the simulation guide. These STM32 projects do not establish Arduino support or MATLAB/Simulink real-time control.

Project XML, local file references, source-code consistency and HEX checksums have been checked. Builds, MATLAB simulation and hardware operation have **not** been executed for this package. Included precompiled firmware has not been rebuilt; select it only after checking the exact hardware and project context.

## Frequently asked questions

**Which encoder scale should I use?** The 20:1 Hall projects use 13 × 4 × 20 = 1040 counts per output revolution; the 30:1 projects use 1560. Do not interchange them without a hardware-specific engineering change.

**Is the USB connector always the same?** Some guide illustrations show Micro-USB. The 2024 C03C schematic shows USB-C, as do current product configurations. Identify your board before choosing a cable.

**Should I set the upright ADC value to 3100 or 3110?** These are version-specific examples. Other projects use different constants. The downward value of 1020 ± 10 describes a different physical position. Keep the selected project's calibration and follow its matching procedure.

**Does every project support automatic swing-up?** No universal claim applies. Linear LQR projects include energy-based swing-up code; rotary LQR documentation describes stabilization. Use the selected project's operation and control logic.

**Can the LSIP870 run this single-stage firmware?** Compatibility is not established. Its controller and double-stage mechanism differ; this package does not contain a matching LSIP870 application.

## Troubleshooting

| Symptom | Checks |
|---|---|
| No serial port | Use a data-capable cable; identify the USB interface; install its matching official driver |
| No monitoring data | Check COM port, firmware output mode and the documented 128000 baud setting; close other serial applications |
| Programming fails | Confirm target MCU, boot/reset method and power; disconnect monitoring software; verify the selected HEX and interface |
| Motion or angle is incorrect | Stop motion, check sensor type, encoder direction, gear ratio and calibration against the selected project |
| An IDE reports missing files | Extract the complete project to a short local path; preserve relative directories and use its recorded compiler / device pack |

## Product information and technical support

Use the [product page](https://shop.lucsysrobotics.com/products/2nd-stage-linear-1st-stage-linear) for current configurations and to contact our team. Include the exact model, controller revision, motor/encoder details, selected project path and error messages.

Maintained by LucSys Robotics.
