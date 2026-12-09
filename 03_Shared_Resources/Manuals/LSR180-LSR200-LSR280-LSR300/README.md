# LSR180 / LSR200 / LSR280 / LSR300 family development resources

[Complete model-specific development resources](https://github.com/LucSys-Robotics/technical-resources/blob/main/01_Products/README.md)

## Downloads

- [English development manual](../LucSys_LSR100_LSR180_LSR200_LSR280_LSR300_User_and_Development_Manual.pdf)
- [Shared ROS 2 / STM32 communication guide](../LucSys_ROS2_STM32_Communication_Guide.pdf)
- [C63A V2.1 / V2.2 electrical references](../../Electrical/controllers/README.md)
- [ROS 2 Humble URDF, meshes and launch documentation](../../URDF_and_Mesh/README.md); [package ZIP downloads](../../URDF_and_Mesh/README.md)

## Configuration and version limits

Choose the precise model and drive configuration in the platform index. A family name is not proof of a particular controller, encoder, motor, firmware or package. Electrical references apply only to matching board revisions and depicted configurations. Do not transfer electrical or safety parameters to a related model. In particular, LSR550 and LSR550A are separate, and LSR200 and LSR200Auto are separate selections.

## Development FAQ

[Source availability, setup, wiring and integration questions](https://github.com/LucSys-Robotics/technical-resources/blob/main/03_Shared_Resources/Compatibility_and_Support/FAQ.md).

## ROS 2 chassis-driver source

[Humble source and Quick Start](../../ROS2_Drivers/chassis-drivers/humble-20260903/README.md) · [Development FAQ](../../ROS2_Drivers/README.md). This is a serial hardware driver, not only a URDF package. Three packages built in Ubuntu 22.04 / Humble ARM64 and passed a virtual-serial command/feedback test. Select it by the actual protocol and firmware; no all-configuration compatibility or safety guarantee is implied.
