# Firmware selection and version matching

Use the [existing firmware index](../STM32_Firmware/README.md), [build guides](../STM32_Firmware/build/README.md) and [model downloads](../../01_Products/README.md). The newly supplied C50C 20261104 default archive matches the already-reviewed original; there is no evidence requiring a replacement release.

## Select before building or flashing

Record the LucSys model/configuration, physical controller revision, MCU, motor/driver, encoder type, chassis kinematics, TYPE and currently working firmware. Match all of them to the project's documentation. A folder date, a ROS `car_mode` string or a URDF name is not a firmware selector.

The current LSR550 C50C reference uses STM32F407VE and Keil ARM Compiler 5.06 update 7, with `Akm_Car`, `Diff_Car`, `Mec_Car`, `4WD_Car` and `Omni_Car` targets. Select the exact configuration and preserve its existing calibration. Other controllers and LSR550A use their own resource pages.

## Revision and branch limits

Supplier C50A/B/C documentation records motor IO changes: the B-motor selection changes between PB15 and PC0 across C50A/B, and the D-motor selection changes between PA4/PA5 and PC12/PA8 across C50B/C. These are revision distinctions, not instructions to rewire a board. Follow the exact drawing and project.

Hall, GMR, open-loop and eight-drive master/slave branches are not interchangeable defaults. Eight-drive requires its documented paired topology; selecting a four-wheel target and changing a name is insufficient. Legacy F103/F405/F407 and wireless-bootloader projects remain separate. Special branch board/encoder mappings and tool redistribution rights are unresolved, so no new downloads are offered for them.

## Protect calibration

Before an Ackermann update, record the vehicle's actual steering center/zero and its matched firmware settings. A manual's sample value is not your vehicle's calibration. Keep a versioned backup of the original project/configuration and the documented recovery path. Do not change PID, encoder scaling, battery thresholds, self-checks or protocol fields to make a mismatched project appear to work.

## Acceptance after an authorized update

Verify the reported firmware/TYPE, correct feedback direction and sensor readings before motion. Use the exact configuration's commissioning procedure with physical stop access. Confirm communication loss, emergency stop and power isolation according to the delivered hardware/firmware evidence; a ROS timeout does not prove these functions. No firmware compilation, flashing or vehicle validation was performed for the new documentation.

See [hardware troubleshooting](Hardware_Troubleshooting.md) for faults; do not use diagnostic firmware that disables self-checks as a routine repair.
