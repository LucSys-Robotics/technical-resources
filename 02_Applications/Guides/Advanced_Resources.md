# Advanced and legacy resource boundaries

Autoware, manipulation, simulation, calibration and legacy applications require their own platform-specific integration. They are not automatically LSR550 software. No new runtime capability, model compatibility or preinstallation is asserted here.

## Autoware

Autoware spans sensing, localization, perception, prediction, planning, control, vehicle interfaces, safety monitoring and simulation. Its vehicle/sensor kits and vehicle interface are part of the integration; a directory subset is not a complete autonomous-driving stack. Map/model data, accelerator dependencies and weight rights require separate review. The supplied large data archive is not uploaded or linked as an available release.

Use the [Autoware Foundation upstream](https://github.com/autowarefoundation/autoware) to identify supported releases and dependencies. A current upstream version is not automatically compatible with the supplied integration. Before any deployment, match vehicle dynamics/interface, sensors, calibration, maps and compute resources, then establish build/simulation and supervised hardware validation. No such validation is claimed here.

## Manipulation, simulation and calibration

The S300-specific sources reference separate arm vendors/configurations, including Lebai and RealMan. Other workspaces contain Mini/arm and MoveIt resources. These platform labels are not evidence of compatibility with LSR550, LSR550A or every LucSys model. Existing LSR550A chassis-side arm-command firmware does not include all arm-actuator firmware or make another arm SDK interchangeable.

Retain complete robot descriptions, planning/control configuration and vendor arm dependencies when evaluating an authorized setup. Use exact geometry and joint/controller contracts; do not copy safety limits or kinematics from a similar arm. Simulation, calibration and Gazebo/CARLA examples are development aids, not a record of physical validation. No restricted arm SDK or specialized application is newly distributed.

## Legacy ROS

ROS1 sources include room-coverage/IPA resources, detection/face/gesture/color examples, manipulation, calibration and simulation. Foxy and Galactic source sets also exist. They are not distributed in this Humble application collection. This preparation does not port them or promise the same functions on ROS2.

Legacy navigation includes move_base, AMCL, DWA, TEB, Karto and robot_pose_ekf; these are distinct from Nav2 configuration. Arm examples include picking/control and four/six-axis models; ROS2 `stepper_arm` is a separate integration. A150 and Mini configuration labels remain unconfirmed LucSys associations. See [developer tools](Developer_Tools.md) for calibration, visualization, data and simulation boundaries.

Where a concrete customer need requires one of these functions, first establish exact package/version, license, complete dependencies and hardware scope, then validate that narrow configuration. There is no need to download or translate an entire tutorial/video series to establish those facts.

## Included source entry points

[autoware_wheeltec_interface](../Packages/autoware_wheeltec_interface/README.md). See each package for exact environment, dependencies and unverified deployment conditions.
