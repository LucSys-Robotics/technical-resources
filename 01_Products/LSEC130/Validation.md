# Validation and Known Limitations

Review date: 2026-12-23.

| Area | Result |
|---|---|
| ROS 1 Python | Syntax checked. The 2026-12-22 cleanup preserved control code except pose-file selection; the 2026-12-23 change corrects retry bounds and the p-key argument, with shutdown checks between attempts. 12 mocked controller regression tests pass. |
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
- Validate ROS 1 service failure handling on the matched chassis. Retry-count and p-key defects are fixed and covered by mocked tests; synchronous service-call stalls, failed disable commands and caller behavior after retry exhaustion remain runtime/hardware validation items.
- Validate ROS 2 command ownership, cancel/departure behavior and charging feedback; the t/y service-test path has no active server in the inspected base driver.
- Validate the hardcoded voltage thresholds against battery chemistry and voltage reporting. `BatteryCapacity` is not the trigger threshold.
- Verify map localization, station calibration, infrared acquisition/loss, CAN/UART feedback, contact polarity, charging-current readings and stop/departure behavior on the matched hardware.

The S21C source has existing timing comments and configuration values that require toolchain/hardware review, including the project CPU clock description and actual system-clock initialization. Those values were not retuned during documentation preparation.

## ROS 1 Regression Verification (2026-12-23)

The repository test suite passes 23 tests: 12 controller regression tests and 11 existing resource checks. The new tests execute the production controller class with ROS, time and terminal output mocked; the hardware-facing constructor is not run. They verify success on the first/final attempt, repeated false responses, service exceptions, mixed failures, custom limits (including values above ten), nonpositive limits, service-discovery timeout, shutdown, p-key modes 0/1/2, and the existing flag-publishing path.

Run from the repository root with Python 3:

```bash
python3 -m unittest discover -s tests -v
```

These are executable host tests, not a ROS master/service integration test, catkin build or hardware test. See [the change notes](03_ROS1/Service_Retry_Fix.md) for the interface contract and remaining limits. The 13 existing PDFs were checked for retry/p-key descriptions; no affected text was found, so their layout, technical figures and bytes remain unchanged.
