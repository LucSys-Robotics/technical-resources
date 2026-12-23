# LSEC130 Automatic Charging System

Maintained by LucSys Robotics.

## Product Overview

LSEC130 combines a charging station, an onboard charging controller and chassis integration. ROS navigation brings the robot to a calibrated approach pose; infrared guidance and the matched onboard/chassis firmware perform final docking. Use the documentation for the installed board revision and battery configuration.

## System Architecture

`ROS navigation -> approach pose -> chassis/onboard docking control -> station contacts`

The S21C station emits the infrared pattern. The onboard controller receives infrared and monitors charging signals. The chassis controller manages motion and exchanges status with the host. The charger must match the battery chemistry, cell count and charging limits.

## Supported Hardware

| Item | Resources in this release | Qualification |
|---|---|---|
| Charging Station Controller S21C | Schematic, layout, connector guide, Keil source and original HEX | STM32F103RC project; schematic identifies STM32F103RCT6. No new hardware test performed. |
| Onboard Controller S23C V2.0 | Controller/wiring diagram, layout, connector guide and MCU allocation | Hardware documentation only; no verified S23C V2.0 firmware image in this release. |
| IR emitter and receiver | Schematics and mechanical reference models | Check connector orientation against the actual assembly. |
| Chassis controller | Existing [firmware selectors](../../03_Shared_Resources/STM32_Firmware/README.md) | Keep the exact controller, motor, encoder and configuration selection. |

## Compatible Robot Platforms

Product-level charging functionality is documented for LSR550 4WD Premium Oscillating Axle Suspension / PRO / Jetson Orin Nano Super 8GB with the optional LSEC130 kit and matched integration, alongside the previously documented LSR550 2WD Standard + Orin Nano Super automatic-charging configuration. See the [shared charging FAQ and prerequisites](../../03_Shared_Resources/Compatibility_and_Support/FAQ.md#lsr550-automatic-charging). This does not qualify other LSR550 variants, LSR550A or LSR200Auto.

Charging functions present in source do not establish that a particular delivered robot has matching hardware, firmware, battery thresholds or wiring. The product-function statement is not a new build, runtime, hardware or safety-test result for the published source. There is no universal chassis-driver replacement in this kit.

See the [LSEC130 dry-environment requirements](../../03_Shared_Resources/Compatibility_and_Support/FAQ.md#lsec130-dry-environment) and [charging details still requiring evidence](../../03_Shared_Resources/Compatibility_and_Support/FAQ.md#lsr550-charging-unconfirmed).

Existing users retain their working chassis and navigation workspace. Standalone-kit users need a matched chassis driver, charging feedback and firmware integration before running docking commands.

## Package Contents

| Location | Contents |
|---|---|
| [01_Documentation](01_Documentation/) | Four English manuals |
| [02_Hardware](02_Hardware/README.md) | S21C, S23C V2.0 and infrared hardware references |
| [03_ROS1](03_ROS1/README.md) | ROS 1 installation and link to the single maintained ROS 1 package |
| [04_ROS2](04_ROS2/README.md) | ROS 2 installation and links to the existing application packages |
| [05_STM32](05_STM32/README.md) | Firmware project selection and build instructions |
| [06_Firmware](06_Firmware/README.md) | S21C HEX and file checksum |

Source is maintained under the shared ROS and STM32 directories, not copied into each product folder.

## Hardware Connections

Use the [Wiring Guide](01_Documentation/Wiring_Guide.pdf), [S21C connector guide](02_Hardware/Charging_Station_S21C/S21C_Connector_Guide.pdf) and [S23C V2 connector guide](02_Hardware/Onboard_Controller_S23C_V2/S23C_V2_Connector_Guide.pdf). The onboard [controller and wiring drawing](02_Hardware/Onboard_Controller_S23C_V2/S23C_V2_Controller_and_Wiring.pdf) has two sheets: circuit and wiring.

Disconnect the charger and battery before assembly. Match labelled polarity and CAN_H/CAN_L, not wire colour alone. Charging power, controller supply and CAN are separate connections. Match the actual battery and charger; example values in the manuals are configuration-specific.

## ROS 1 Installation

See [ROS 1 setup](03_ROS1/README.md). The package is `auto_recharge_ros`; the node is `auto_recharger`, launched by `auto_recharger_node.launch`. It requires the matched chassis `/set_charge` service with type `turtlesim/Spawn` in addition to the feedback topics. The ROS 2 chassis driver is not a ROS 1 substitute.

The 2026-12-23 ROS 1 fix limits failed `/set_charge` attempts to `max_callcount` (10 total attempts by default), stops retrying on success or ROS shutdown, and makes the lowercase `p` key reapply the current charging mode. The service interface is unchanged. See the [fix and regression-test notes](03_ROS1/Service_Retry_Fix.md). Mocked host tests pass; ROS runtime and unattended docking are not hardware-validated.

## ROS 2 Installation

See [ROS 2 setup](04_ROS2/README.md). The existing `auto_recharge_ros2` package remains the maintained ROS 2 implementation. The executable is `auto_recharge`, and the node is `auto_recharger`. The 2024 replacement driver is not installed over the current LucSys chassis driver.

## Configuration

| Setting | ROS 1 | ROS 2 |
|---|---|---|
| Station pose file | `LUCSYS_CHARGER_POSITION_FILE`; default `~/.ros/lucsys/ros1/Charger_Position.json` | Existing `LUCSYS_CHARGER_POSITION_FILE` environment override |
| `car_mode` | `/wheeltec_robot/car_mode` parameter | `robot_info.car_mode` in the selected YAML |
| Battery capacity | `/robot_BatteryCapacity`, mAh | `robot_info.BatteryCapacity`, mAh |
| `diff_point` / `diff_angle` | Private parameters set by the launch file | `robot_info.diff_point` / `robot_info.diff_angle` |
| YAML configuration | Not used by this ROS 1 package | `LUCSYS_CHARGER_CONFIG_FILE` selects the writable `robot_info.yaml` |

The JSON keys are `p_x`, `p_y`, `orien_z`, `orien_w`. They store the offset approach pose used by navigation. Back up an existing calibrated file before changing paths. The sample file is not a calibration for your site. Source the workspace and set environment overrides in the terminal running the charging node.

## Mapping and Navigation

Use the commands in the separate [ROS 1 guide](03_ROS1/README.md#mapping-and-navigation) or [ROS 2 guide](04_ROS2/README.md#mapping-and-navigation). ROS 1 commands were checked against the Noetic JP515 2025-12-26 chassis workspace; ROS 2 commands use the maintained Humble package collection. Bringup remains dependent on the installed robot, sensors and navigation dependencies.

## Charging Station Calibration

With the map and localization active, set the RViz pose tool topic to `charger_position_update`. Mark the physical station position and heading. Inspect the `MarkerArray` topic: `/path_point` for this ROS 1 package; `/goal_marker` for ROS 2. Both use the `map` frame for station visualization.

The example approach offsets are 1.2 metres and -15 degrees. Check clearance, receiver orientation and the actual approach path before using them. Recalibrate after moving the station or changing the map origin; keep the pose file associated with its map.

## Automatic Docking

Run the charging node in an interactive terminal. `q` starts the return/docking sequence; `e` stops the sequence. When already charging, the stop routine commands a forward departure before stopping. This key is not an emergency stop. Keep the departure path clear and preserve the robot's existing emergency-stop procedure.

Confirm `PowerVoltage`, `robot_charging_flag`, `robot_charging_current` and `robot_red_flag` against the actual chassis feedback. Command topics, frame names, serial/CAN protocols and state-machine values are retained.

ROS 1 uses `/set_charge` during its normal mode-setting path. In the retained ROS 2 base source, the corresponding service server is commented out; the ROS 2 q/low-voltage topic path differs from its t/y service-test path. Do not treat t/y as a validated alternative docking procedure.

## Low-Battery Return

Keep navigation and charging active with a calibrated station pose. The retained host code uses 20 V for `Plus` and 10 V for `Mini` low-voltage checks, with filtering; these are code defaults, not recommended thresholds for every battery. `BatteryCapacity` changes the time estimate, not the voltage trigger. Review battery chemistry, voltage scaling and the chassis integration before enabling unattended return. Changing the model name alone does not validate those thresholds.

## STM32 Firmware

Open the [S21C Keil project](../../03_Shared_Resources/STM32_Firmware/controllers/S21C/20230807/USER/LSEC130_S21C.uvprojx). The target remains STM32F103RC with the high-density startup file. [Build and provenance details](05_STM32/README.md) distinguish the cleaned source from the supplied HEX. S21C firmware must not be programmed into an onboard or chassis controller.

## Troubleshooting

| Symptom | Check |
|---|---|
| File-not-found at startup | Initialize a writable pose file and select its path; for ROS 2 also select the YAML file. |
| No station marker | ROS 1 uses `/path_point`; ROS 2 uses `/goal_marker`. Check the `map` frame and pose update topic. |
| ROS 1 cannot set charging mode | Check `/set_charge` availability, its `turtlesim/Spawn` type and chassis communication. Failed calls now stop at the configured attempt limit. |
| ROS 2 waits at startup | Confirm Nav2 is active and the workspace/sensor configuration is complete. |
| Charging current stays at zero | Check the actual CAN wiring, onboard power and matched firmware. |
| Station approach is incorrect | Recheck localization, calibration, offsets, receiver direction and clearance. |
| Early low-battery return | Check voltage scaling and the hardcoded model-specific thresholds. Capacity is not the trigger threshold. |

## Documentation and Downloads

- [Development Manual](01_Documentation/Development_Manual.pdf)
- [User Guide](01_Documentation/User_Guide.pdf)
- [ROS 2 Docking](01_Documentation/ROS2_Docking.pdf)
- [Wiring Guide](01_Documentation/Wiring_Guide.pdf)
- [S21C firmware](06_Firmware/README.md)
- [Validation and known limitations](Validation.md)

No robot motion, programming or charge/discharge tests were performed for this publication.
