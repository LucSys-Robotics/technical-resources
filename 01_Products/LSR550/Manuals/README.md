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

<a id="standard-battery-specification"></a>

For battery specifications and available configurations, see the [product links](../README.md#product-overview). Before powering external devices, verify the actual auxiliary output voltage, current rating and connector pinout; battery voltage alone does not establish an auxiliary supply or compute-module compatibility.
