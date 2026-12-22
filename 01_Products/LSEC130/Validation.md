# Validation and Known Limitations

Review date: 2026-12-22.

| Area | Result |
|---|---|
| ROS 1 Python | Syntax checked; AST comparison confirms control code is unchanged apart from the documented pose-file path selection and `os` import. Comments and user messages are translated. |
| ROS 1 package | Runtime imports declared; catkin Python and launch/data install rules added; launch XML parsed. |
| ROS 2 Python | Syntax checked; normalized AST matches the existing LucSys version, with only 19 terminal-display strings translated. |
| ROS 2 compatibility | Package, executable, topics, service types, parameter names and existing environment-path overrides retained. Historical source URLs remain available. |
| S21C source | 75 C/header/assembly files checked; executable tokens unchanged. UTF-8 output and English comments. |
| S21C project | Source/include references checked; STM32F103RC, startup and memory settings preserved. |
| S21C HEX | Intel HEX records, checksums, EOF and Flash address range checked; the distributed image is unmodified. |
| PDFs | 13 documents / 49 pages rendered and reviewed. Placeholder commands removed; ROS-version marker topics corrected; original technical figures retained. |
| Mechanical references | STEP DATA sections unchanged; only file-name header text normalized. |
| Original inputs | Preserved; processing performed in an independent staging area. |

No catkin, colcon or Keil compilation was performed: the matching toolchains are unavailable in the preparation environment. Static verification is not build verification. No robot motion, firmware programming, charging or discharge test was performed.

## Required Follow-up Before Operation

- Establish the exact S23C V2.0 firmware/source match. No substitute onboard firmware is distributed.
- Confirm complete chassis/controller/motor/encoder/battery compatibility for the installed robot.
- Correct and validate ROS 1 service failure handling: its existing retry loop tests the limit value rather than the retry counter. This was not changed during source cleanup.
- Validate ROS 2 command ownership, cancel/departure behavior and charging feedback; the t/y service-test path has no active server in the inspected base driver.
- Validate the hardcoded voltage thresholds against battery chemistry and voltage reporting. `BatteryCapacity` is not the trigger threshold.
- Verify map localization, station calibration, infrared acquisition/loss, CAN/UART feedback, contact polarity, charging-current readings and stop/departure behavior on the matched hardware.

The S21C source has existing timing comments and configuration values that require toolchain/hardware review, including the project CPU clock description and actual system-clock initialization. Those values were not retuned during documentation preparation.
