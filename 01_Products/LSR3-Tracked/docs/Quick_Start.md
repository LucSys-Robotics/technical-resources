# LSR3 Tracked | Quick start

We provide this guide for the LSR3 Tracked controller and mechanical kits. The controller, sensors, battery and accessories depend on your purchased configuration. Check your order before following electronic instructions.

## First power-on
1. Inspect the chassis, tracks, wires and battery for shipping damage. Assemble the mechanical kit using the matching Standard or Premium guide.
2. Raise the tracks clear of the bench. Keep hands and loose objects away from moving parts. Confirm the battery voltage, polarity and connector before connecting it.
3. Connect the battery and turn on the main switch. The indicator and OLED should illuminate on the documented controller configuration.
4. With motors disabled, turn the right track by hand to select a mode. Press the user key to finish selection. A subsequent short press toggles motor enable; check the OLED `OFF` / `O-N` state.
5. Test at low command values with tracks raised; stop before placing the robot on the floor. Disconnect power before changing wires.

## Operating modes
| Mode | Purpose | Required hardware |
| --- | --- | --- |
| APP | Direction commands and parameter tuning | Compatible serial Bluetooth module and app |
| PS2 | Joystick control | Compatible paired gamepad and receiver |
| CCD | Optical line following | Compatible linear CCD module and indoor track |
| ELE | Inductive line following | Compatible inductive sensor and energized track |

These are firmware modes, not a statement that every accessory is included. The legacy program has no verified communications-loss watchdog. Never rely on a radio stop command as the sole means of stopping the robot. Pair and verify the PS2 receiver before enabling motors; uncontrolled motor movement is possible if pairing is incomplete.

## Battery care
The supplied reference firmware disables motor outputs when the sampled voltage is below 7.4 V. This is a software threshold, not a guarantee of battery protection. Confirm your battery chemistry and cell count; use the specified charger and do not use the 7.4 V threshold for other pack configurations. Charge under supervision on a suitable nonflammable surface. Do not use a damaged or swollen pack.

## Tuning and monitoring
In app mode, request the stored settings before adjusting speed, proportional and integral gains. Change one setting at a time with tracks raised. Save only validated parameters to Flash. The legacy guide lists speed 30, KP 12, KI 12; the source initializes KP/KI to 62 before reading Flash. Do not assume either value matches your actual controller. Read the current values and record them first.

A long press (approximately 2 seconds) toggles PC waveform mode. USART1 operates at 128000 baud in this mode. The OLED and app telemetry pause, while app receive remains active. The first two waveform channels are left and right encoder counts. The third channel is zero in the current code.

For wiring and development, see [Hardware interface guide](../hardware/Hardware_Interface_Guide.md), [Serial protocol](Serial_Protocol.md), and [Firmware programming](../firmware/README.md).
