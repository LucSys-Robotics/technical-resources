# Hardware references

Use the [C03C schematic](Schematics/C03C_Controller_Schematic.pdf), [baseboard schematic](Schematics/Baseboard_Schematic.pdf) and [pin assignments](Pin_Assignments.pdf) only with the corresponding single-stage controller and baseboard.

The documented platform uses STM32F103C8T6, a TB6612FNG motor driver and a WDD35D4 resistive angle sensor. GMR angle-sensor firmware is a separate selection. The documented motor-drive channel is channel B. Check connector orientation and the actual board before connecting power or signals.

The single-stage guides describe 12 V operation, a 13-line Hall encoder with 20:1 reduction (1040 quadrature counts per output revolution), 128000-baud monitoring, a 5 ms control interrupt and a 25 ms position-control update. These are scoped to the documented implementation; the 30:1 projects use 1560 encoder counts. They are not universal LSIP870 parameters.

## Revision and calibration notes

- Guide illustrations can show Micro-USB; the C03C schematic dated 2024-06-20 uses USB-C. Check the fitted connector.
- Upright examples of 3100 and 3110 are not interchangeable calibration instructions. Firmware branches also contain 3145, 3060 and 3040 references. Preserve the selected project's values until calibrating that exact unit.
- The 1020 ± 10 downward-position reading and the upright reference describe different states.
- The GMR source uses PA3 / TIM2 channel 4 for PWM angle capture. Do not treat it as an LSIP870 motor-encoder application.
- LSIP870 is listed with STM32F103RCT6; no matching LSIP870 electrical schematic or firmware is included here.

Maintained by LucSys Robotics.
