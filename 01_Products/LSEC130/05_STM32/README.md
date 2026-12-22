# STM32 Project Selection

## Charging Station S21C

The shared [S21C project](../../../03_Shared_Resources/STM32_Firmware/controllers/S21C/20230807/) contains the Keil MDK project, startup code, CMSIS, STM32 peripheral library and application sources. Open `USER/LSEC130_S21C.uvprojx` and select target `S21C`.

- Device: STM32F103RC (the board schematic identifies STM32F103RCT6).
- Startup: `CORE/startup_stm32f10x_hd.s`.
- Project memory: Flash `0x08000000`, size `0x40000`; RAM `0x20000000`, size `0xC000`.
- Infrared outputs: PA0 and PA1 in `HARDWARE/RED_Make.c`.
- Existing output settings: `OBJ/LSEC130_S21C`; the build generates the selected output formats.

Use a compatible Keil ARM toolchain for this legacy project. No Keil compiler is available in the preparation environment, so the project has not been rebuilt. Source and include references were checked statically. Application C/assembly code tokens are unchanged; edits cover comments, encoding and project naming. One nonexistent, unused MPU6050 include-directory entry and per-user debug/UI records were removed. The target device, startup, memory, clocks, delays, GPIO, watchdog, infrared timing and display data are retained.

The [distributed HEX](../06_Firmware/README.md) is the original image packaged with the S21C source. It is not a new build of the cleaned source and has not been hardware-tested in this publication.

## Onboard Controller S23C V2.0

Current [hardware documentation](../02_Hardware/Onboard_Controller_S23C_V2/) is included. A source project and HEX confirmed for S23C V2.0 were not established by this review. Do not program a station image, chassis image or another board revision into this controller.

## Chassis Controller Integration

Use the existing [chassis firmware selector](../../../03_Shared_Resources/STM32_Firmware/README.md), including its exact controller, chassis target, encoder and motor selection. Current C50C and LSR550A resources already contain automatic charging integration. Their presence does not prove an assembled robot is qualified with S23C V2.0. No existing chassis firmware is overwritten by this release.
