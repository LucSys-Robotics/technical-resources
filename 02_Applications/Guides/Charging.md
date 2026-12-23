# Charging application integration

This guide covers the Humble `auto_recharge_ros2` source and its dependencies. The [auto_recharge_ros2 reference package](../Packages/auto_recharge_ros2/README.md) is included. Charger hardware/firmware mapping and vehicle validation remain Unverified; source delivery does not establish an installed charging feature.

## Separate the functions

The implementation combines navigation to a saved charger pose, IR-assisted near-field docking, charging feedback and a low-voltage trigger. These are separate requirements. A near-field docking routine is not evidence of reliable return from another room; that additionally requires a valid map, localization, route and reachable approach pose.

| Interface in inspected source | Role |
|---|---|
| `PowerVoltage` (`std_msgs/Float32`) | Voltage input; not a universal battery state-of-charge measurement |
| `robot_charging_flag` (`std_msgs/Bool`) | Charging-state feedback |
| `robot_charging_current` (`std_msgs/Float32`) | Charging-current feedback |
| `robot_red_flag` (`std_msgs/UInt8`) | IR/docking indication |
| `/charger_position_update` (`geometry_msgs/PoseStamped`) | Charger-pose update; persisted configuration must match the map |
| `/odom` | Odometry input |
| `/chassis_security` (`std_msgs/Int8`), `robot_recharge_flag` (`std_msgs/Int8`) | Controller-specific integration outputs |
| `/cmd_vel`, `/goal_marker` | Motion command and visualization outputs |
| `/set_charge` client using `turtlesim/srv/Spawn` | Nonstandard service contract; mode encoded in `x` |

Relative topic names depend on namespace. Do not substitute a guessed service type or infer a universal charging API from `/set_charge`. The source entry point is `auto_recharge` in package `auto_recharge_ros2`; the package is now provided here with its configuration templates and dependencies documented.

## Prerequisites and commissioning

Establish the exact charger, IR receiver, contact arrangement, controller firmware/protocol, battery chemistry/capacity and safe charging behavior first. Then verify navigation/localization and one command owner. Review the saved charger-pose JSON and map association privately; do not reuse another site's location.

The inspected keyboard flow uses `q` for return/docking, `e` to stop and `t`/`y` for charge-service modes. Its `q` path depends on IR detections and navigation state. These are implementation observations, not recommended universal controls. Do not issue charge-service requests on an unmatched controller.

Source defaults include different Plus/Mini voltage ranges and a capacity assumption. They have **not** been confirmed for the documented LSR550 LiFePO4 battery. No thresholds, PID or safety behavior were changed. The battery specification alone does not validate low-voltage trigger accuracy, contact detection or charge termination.

Before any future hardware validation, separate tests for feedback visibility, map return, final approach, contact detection, current response, cancellation, lost localization, missing IR and communication loss. Use matched hardware with physical safety controls and record each outcome. Until that evidence exists, software presence must not be represented as automatic charging being installed or verified.

## Configuration and actual source flow

Copy the installed `Charger_Position.json` and `robot_info.yaml` to a writable private configuration directory. Set `LUCSYS_CHARGER_POSITION_FILE` and `LUCSYS_CHARGER_CONFIG_FILE` to those paths before `ros2 run auto_recharge_ros2 auto_recharge`. This path override is a packaging fix; original battery values and poses were not changed. Record a pose for the current map rather than using the sample coordinates.

The low-voltage branch counts more than five low readings while not charging, cancels navigation, sets the return flag (with a separate Ackermann branch) and sends the stored charger pose to Nav2. Source thresholds are Plus below 20 V / Mini below 10 V; charge completion uses Plus above 25 V / Mini above 12.5 V with a counter. These are preserved source observations, **not LSR550 settings or recommended battery limits**.

The `q` path may skip map navigation after at least three IR indications. After a successful map goal, an IR indication enables docking; otherwise the source initiates a rotation search and stops after its configured search condition. Near-field control is handed off through controller-specific flags and firmware feedback. Inspect `auto_recharger.py` callbacks and `Pub_Recharger_Flag`; no generic docking algorithm or universal charger protocol is supplied.

The public base driver leaves the `/set_charge` service server commented out. The application client remains present, so the `t`/`y` service test path is not available from that driver as-is. The server remains disabled in this reference implementation. Feedback-loss, map-change, failed-navigation, IR-loss, contact/current and stop behavior still require matched-hardware validation.

## LSEC130 module resources

See the [LSEC130 documentation and integration guide](../../01_Products/LSEC130/README.md) for current board drawings, separate ROS 1/ROS 2 commands and S21C firmware. See the [configuration-specific product charging FAQ](../../03_Shared_Resources/Compatibility_and_Support/FAQ.md#lsr550-automatic-charging) for the stated LSR550 4WD PRO and 2WD Standard functionality. That product scope does not establish a new controller/firmware mapping or raise the validation level of this source snapshot. Follow the [station environmental limits](../../03_Shared_Resources/Compatibility_and_Support/FAQ.md#lsec130-dry-environment).
