# Serial protocol | Reference firmware

Use this source-level reference to plan integration with an external controller. We have not verified the frames on physical hardware in this release. It is not a ROS driver or a calibrated SI-velocity interface.

## USART3 receive interface
9600 baud, 8 data bits, no parity, 1 stop bit; Bluetooth serial input, APP mode. Send one raw byte (not an ASCII hex string). The firmware also accepts raw numeric direction values 0–9, but only 0–8 are handled by `Get_RC`.

| Hex | ASCII | Direction |
|---|---|---|
| 41 | A | Forward |
| 42 | B | Forward-right |
| 43 | C | Right turn |
| 44 | D | Reverse-right |
| 45 | E | Reverse |
| 46 | F | Reverse-left |
| 47 | G | Left turn |
| 48 | H | Forward-left |
| 5A | Z | Stop |

The controller starts disabled. Enable only after selecting APP mode and raising the tracks. Direction is latched; no communication-timeout stop was identified in the source. Provide an independent physical power disconnect.

## App parameters (implementation reference)
`USART3_IRQHandler` starts collecting a frame on `{` (0x7B) and processes it on `}` (0x7D). The parser examines byte index 1 for ASCII `0` (speed setting), `1` (KP), or `2` (KI), and accumulates decimal digits from index 3 through the last stored byte. Index 3 `P` requests parameters; index 3 `W` requests Flash storage. Index 1 `#` bypasses the numeric path. These observations are not a verified wire-format contract; do not send arbitrary or oversized frames. The 50-byte receive buffer has no visible length guard. Validate and harden this parser before exposing it to untrusted devices.

## Outgoing app telemetry
The formatting strings in `APP_Show` are:
- `{C<speed>:<KP>:<KI>:0:0:0:0:0:0}$` — parameter response.
- `{A<left_scaled>:<right_scaled>:<battery_estimate>:<servo_scaled>}$` — compact display values.
- `{B<servo>:<voltage_centivolts>:<left_encoder>:<right_encoder>}$` — waveform data.

The supplied `fputc` implementation routes `printf` to USART3 when `Flag_Show == 0` and USART1 when `Flag_Show == 1`. Confirm this routing in your build. Servo-related fields are legacy values; active servo output is commented out. Voltage and encoder units are raw implementation units, not necessarily calibrated physical velocities.

## USART1 waveform mode
128000 baud; `DataScope` packages encoder counts on channels 1 and 2 and zero on channel 3. Refer to the included DataScope encoder for byte framing. No serial command-to-SI-velocity interface is provided by this firmware.
