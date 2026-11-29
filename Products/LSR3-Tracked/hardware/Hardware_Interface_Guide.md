# Hardware interface guide

Our reference controller uses an STM32F103C8T6-class MCU, dual A4950 motor drivers and incremental encoder feedback. Confirm that the board layout and connector orientation match the drawings before applying power. These schematics describe the documented reference revision, not every possible LSR3 configuration.

| Interface | Signal / connection | Notes |
|---|---|---|
| J2 motor/encoder | PA0, PA1 encoder; BO1/BO2 motor; 5V/GND | TIM2 encoder; verify pin order against drawing |
| J3 motor/encoder | PA6, PA7 encoder; AO1/AO2 motor; 5V/GND | TIM3 encoder; verify pin order against drawing |
| Motor driver | PB6–PB9 / TIM4 PWM | Dual A4950 H-bridges |
| Bluetooth | PB10 USART3 TX, PB11 USART3 RX; 5V/GND shown | 9600 baud; verify module logic levels; common ground |
| PC communication | PA9 USART1 TX, PA10 USART1 RX | CH340G USB-to-UART on MCU board; 128000 baud waveform output |
| Battery monitor | PB1 ADC, divider OUT | Reference firmware uses 11:1 divider |
| CCD | P1: PA3, PA2, PB0, 3V3, GND | See connection table below |
| SWD | PA13 SWDIO, PA14 SWCLK, GND, reference supply | Match probe and target voltage; avoid back-powering |
| PS2 | 9-pin connector | Use matching receiver, check schematic and wiring |

### Optical / inductive sensors
| CCD signal | Board signal |
|---|---|
| GND | GND |
| VDD | 3.3V |
| AO | PB0 |
| CLK | PA2 |
| SI | PA3 |

For the documented inductive sensor, O1, O2 and O3 connect to PB0, PA2 and PA3 respectively; VCC and GND connect to the matching header. Verify sensor supply and connector pinout before connection. Use a matching track and avoid strong ambient light for optical CCD operation.

## Circuit references
- [Chassis mainboard](Chassis_Mainboard_Schematic.pdf)
- [STM32 controller](STM32_Controller_Schematic.pdf)
- [A4950 motor driver](A4950_Motor_Driver_Schematic.pdf)
- [Power supply](Power_Supply_Module_Schematic.pdf)
- [Battery voltage monitoring](Battery_Voltage_Monitoring.pdf)

Do not connect a host's 5 V logic output to a 3.3 V MCU input without confirming tolerance. Isolate motor power during initial communications tests.
