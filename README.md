# LucSys Robotics — Technical Resources

Select your robot model to access firmware, ROS 2 packages, URDF/meshes, electrical drawings, manuals and CAD files.

| Start here | Find what you need |
| --- | --- |
| [**Robot Resources — Browse by Model**](Robot-Resources/) | Open model folders and download actual ZIP, PDF and STEP files |
| [**Development Source**](https://github.com/LucSys-Robotics/technical-resources/releases/tag/development-source-20261123) | 7 STM32 archives, 1 ROS 2 driver archive, 26 model packages and versioned SHA256 checksums |
| [**Technical Documentation**](manuals/README.md) | Development manuals, communication protocol, wiring and controller references |

## Development resources

| Resource | Entry point |
|---|---|
| Browse by Robot Model | [Model guides](models/README.md) · [Downloadable resources](Robot-Resources/) |
| Getting Started | [Application Quick Start](ros2/applications/Quick_Start.md) · [Compatibility matrix](manuals/Compatibility_Matrix.md) |
| ROS 2 Applications | [Functions and 37 source packages](ros2/applications/README.md) |
| STM32 Firmware & Drivers | [Firmware](firmware/README.md) · [ROS 2 chassis drivers](ros2/chassis-drivers/humble-20260903/README.md) |
| URDF, CAD & Robot Models | [Robot models](platforms/README.md) · [Controller CAD](cad/controllers/README.md) |
| Hardware & Troubleshooting | [Hardware troubleshooting](manuals/Hardware_Troubleshooting.md) · [Compute deployment](manuals/compute/README.md) · [Sensors](manuals/sensors/README.md) |
| Software Usage | [Free access, development and commercial use](SOFTWARE_USE_POLICY.md) |
| FAQ | [Technical FAQ](FAQ.md) |

## Additional product and development resources

- [LSR3 Tracked — assembly guides, CAD, electrical drawings and firmware](Products/LSR3-Tracked/)

LSR3 Tracked includes STM32 development tutorials: basic peripheral examples, not vehicle firmware. [Third-party notices](THIRD_PARTY_NOTICES.md).

[Development FAQ](FAQ.md) · [Complete model download table](platforms/README.md) · [Product information and ordering](https://shop.lucsysrobotics.com/)

## Before connecting hardware

Match the controller revision, firmware target, drive configuration, motors and encoders to your robot. Use revision-specific electrical drawings and verify voltage/pinout before connection. Commission with controlled motor movement and emergency-stop access; software zero velocity is not physical power isolation.

Maintained by LucSys Robotics. Package-specific licenses and third-party copyright notices remain applicable. Public source availability does not grant an additional open-source license.

## Existing resource links

<a id="robot-platforms"></a>
<a id="ros-2-humble-platform-downloads"></a>
<a id="configuration-index"></a>
<a id="install-and-preview"></a>
<a id="model-usage-terms"></a>
[Robot platforms, downloads, configuration index and setup](platforms/README.md).

## Deployment and application guides

[Compatibility matrix](manuals/Compatibility_Matrix.md) · [Compute deployment](manuals/compute/README.md) · [Sensors](manuals/sensors/README.md) · [ROS 2 applications](ros2/applications/README.md) · [Hardware troubleshooting](manuals/Hardware_Troubleshooting.md) · [Software use policy](SOFTWARE_USE_POLICY.md)
