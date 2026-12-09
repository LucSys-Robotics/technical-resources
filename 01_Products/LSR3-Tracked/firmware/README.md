# LSR3 Tracked controller firmware

Documentation and packaging maintained by LucSys Robotics. This is the reference Keil project for the documented STM32 controller. We preserve executable C tokens and project structure; comments have been edited for English readability. This snapshot has not been compiled or tested on hardware in this release.

## Build and program
1. Install Keil MDK and a compatible STM32F1 device pack. Open `STM32_Keil_Project/USER/Minibalance.uvproj` and confirm the selected MCU matches your board. The legacy project may require a compatible ARM Compiler version.
2. Build locally. Inspect the linker memory map and ensure program storage does not overlap the Flash parameter address (0x0800E000). Back up the existing firmware and parameters when possible.
3. With motor power isolated, connect a compatible SWD probe to GND, SWDIO, SWCLK and the target reference as required by that probe. Do not connect power outputs together. The firmware configures debug-port disable at startup; connect under reset if required and supported.
4. Alternatively, the documented board has a Micro-USB serial download circuit using CH340G. Confirm its boot/reset wiring and use a compatible STM32 UART bootloader tool. Do not assume every controller revision supports this workflow.
5. Verify target device, firmware, clock, pin assignment and battery threshold. Test with tracks raised, then verify direction, stop behavior and communications-loss response before normal use.

## Code map
| File | Role |
|---|---|
| USER/Minibalance.c | Startup, operating-mode selection and main loop |
| BALANCE/CONTROL/control.c | Differential targets, motor speed PI, stop conditions, sensor modes |
| HARDWARE/MOTOR/motor.c | Motor PWM |
| HARDWARE/ENCODER/encoder.c | TIM2/TIM3 encoder feedback |
| HARDWARE/USART3/usart3.c | Bluetooth receive parser |
| HARDWARE/ADC/adc.c | Battery ADC and sensor inputs |
| HARDWARE/STMFLASH/stmflash.c | Parameter persistence |
| BALANCE/show/show.c | Display and telemetry |

TIM1 is initialized with ARR=49 and PSC=7199. At a 72 MHz timer clock this produces a 5 ms interrupt; alternating branches imply nominal 10 ms speed updates. TIM4 PWM uses ARR=7199 and PSC=0 (nominal 10 kHz). The PI controller uses raw encoder counts. Validate clock and actual timing for the selected MCU.

## Engineering notes
- The voltage cutoff is 7.4 V in the reference code. Verify the battery before operation.
- No explicit receive-buffer bound check or communications-loss timeout was identified; review both before deployment.
- Source and manual gain defaults differ. The source reads saved parameters at startup.
- Servo-related variables remain but the PWM output assignment is commented out. Do not treat them as an active servo interface.
- The original application and library identifiers are preserved where they are part of the code or project paths.

Third-party semiconductor and architecture library notices remain in their corresponding files. See [third-party notices](../../../THIRD_PARTY_NOTICES.md).
