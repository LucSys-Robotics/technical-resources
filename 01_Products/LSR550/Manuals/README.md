# LSR550 series development resources

[Complete model-specific development resources](https://github.com/LucSys-Robotics/technical-resources/blob/main/01_Products/README.md)

## Downloads

- [English development manual](LucSys_LSR550_STM32_Chassis_Development_Manual.pdf)
- [Shared ROS 2 / STM32 communication guide](../../../03_Shared_Resources/Manuals/LucSys_ROS2_STM32_Communication_Guide.pdf)
- [2WD / 4WD wiring diagrams](../Electrical/README.md) and [C50C controller references](../../../03_Shared_Resources/Electrical/controllers/README.md)
- [ROS 2 Humble URDF, meshes and launch documentation](../../../03_Shared_Resources/URDF_and_Mesh/lucsys_lsr550_2wd_description); [package ZIP downloads](../../../03_Shared_Resources/URDF_and_Mesh/README.md)

## Configuration and version limits

Choose the precise model and drive configuration in the platform index. A family name is not proof of a particular controller, encoder, motor, firmware or package. Electrical references apply only to matching board revisions and depicted configurations. Do not transfer electrical or safety parameters to a related model. In particular, LSR550 and LSR550A are separate, and LSR200 and LSR200Auto are separate selections.

## Development FAQ

[Source availability, setup, wiring and integration questions](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/Compatibility_and_Support/FAQ.md).

## ROS 2 chassis-driver source

[Humble source and Quick Start](../../../03_Shared_Resources/ROS2_Drivers/chassis-drivers/humble-20260903/README.md) · [Development FAQ](../../../03_Shared_Resources/ROS2_Drivers/README.md). This is a serial hardware driver, not only a URDF package. Three packages built in Ubuntu 22.04 / Humble ARM64 and passed a virtual-serial command/feedback test. Select it by the actual protocol and firmware; no all-configuration compatibility or safety guarantee is implied.

## Standard battery specification

Confirmed by the LucSys user on 2026-12-07: **24 V, 6000 mAh (6 Ah), LiFePO4**.

This standard battery specification applies to LSR550 2WD, 4WD, ACM (Ackermann), MEC and OMNI across their chassis and sales configurations. The user separately confirmed the same standard battery for LSR550A on the same date.

Endurance varies depending on chassis configuration, payload, onboard electronics and operating conditions. This battery specification does not establish a verified 24 V auxiliary power output, available current for external devices or AGX Orin compatibility. Other robot series do not inherit these specifications.
