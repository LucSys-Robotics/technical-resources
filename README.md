# LucSys Robotics — Technical Resources

Find your robot first, then select the matching firmware, drivers, models and development guides. Shared source is maintained once; product pages bring together the resources for each platform.

## Browse by Product

| Product | Main technical resource page |
|---|---|
| LSR100 | [LSR100 technical resources](models/LSR100/README.md) |
| LSR180 | [LSR180 technical resources](models/LSR180/README.md) |
| LSR200 | [LSR200 technical resources](models/LSR200/README.md) |
| LSR200Auto | [LSR200Auto technical resources](models/LSR200Auto/README.md) |
| LSR280 | [LSR280 technical resources](models/LSR280/README.md) |
| LSR300 | [LSR300 technical resources](models/LSR300/README.md) |
| LSR550 | [LSR550 technical resources](models/LSR550/README.md) |
| LSR550A | [LSR550A technical resources](models/LSR550A/README.md) |
| LSE550 | [LSE550 technical resources](models/LSE550/README.md) |
| LSV550 | [LSV550 technical resources](models/LSV550/README.md) |
| LSR3 Tracked | [LSR3 Tracked technical resources](Products/LSR3-Tracked/README.md) |

## Browse by Function

Reference development source, not a universal compatibility or factory-installation list.

| Function | Guides, packages and requirements |
|---|---|
| SLAM & Mapping | [Explore resources](ros2/applications/README.md#slam--mapping) |
| Localization & Navigation | [Explore resources](ros2/applications/README.md#localization--navigation) |
| Automatic Charging | [Explore resources](ros2/applications/README.md#automatic-charging) |
| Target Following & Tracking | [Explore resources](ros2/applications/README.md#target-following--tracking) |
| Path Planning & GNSS | [Explore resources](ros2/applications/README.md#path-planning--gnss) |
| Multi-Robot Systems | [Explore resources](ros2/applications/README.md#multi-robot-systems) |
| AI & Perception | [Explore resources](ros2/applications/README.md#ai--perception) |
| Voice & LLM Integration | [Explore resources](ros2/applications/README.md#voice--llm-integration) |
| Developer Tools | [Explore resources](ros2/applications/README.md#developer-tools) |

<a id="additional-product-and-development-resources"></a>

<a id="configuration-index"></a>

<a id="deployment-and-application-guides"></a>

<a id="development-resources"></a>

<a id="existing-resource-links"></a>

<a id="install-and-preview"></a>

<a id="model-usage-terms"></a>

<a id="robot-platforms"></a>

<a id="ros-2-humble-platform-downloads"></a>

## Shared Development Resources

| Resource | Browse source and documentation | Downloads / version selection |
|---|---|---|
| STM32 firmware | [Controller and model projects](firmware/README.md) | [Firmware selection](manuals/Firmware_Selection.md) |
| ROS 2 drivers | [Humble chassis driver](ros2/chassis-drivers/humble-20260903/README.md) | [Versioned development release](https://github.com/LucSys-Robotics/technical-resources/releases/tag/development-source-20261123) |
| ROS 2 applications | [37 application and support packages](ros2/applications/README.md) | [Quick Start and workspace integration](ros2/applications/Quick_Start.md) |
| URDF & robot models | [Configuration index and RViz preview](platforms/README.md) | [Model downloads](platforms/README.md) |
| Electrical & wiring | [Controller revisions](electrical/controllers/README.md) | [Model-specific references](models/README.md) |
| CAD & mechanical | [Controller CAD](cad/controllers/README.md) | [LSR3 mechanical resources](Products/LSR3-Tracked/README.md#07-cad--mechanical) · [LSR550A arm STEP](cad/LSR550A/LSR550A_Robotic_Arm.step) |
| Technical manuals | [Manual library](manuals/README.md) | [Hardware overview](Hardware_and_System_Overview.md) · [Troubleshooting](manuals/Hardware_Troubleshooting.md) |

[Direct downloads by model](Robot-Resources/README.md) preserve existing ZIP, PDF and STEP paths. Current source, versioned Release assets and model download copies are distinct: use the recorded version and checksum, not the folder location, to select a file.

LSR3 Tracked [STM32 tutorials](Products/LSR3-Tracked/tutorials/STM32-Basics/) are peripheral learning examples, not vehicle firmware. [Third-party notices](THIRD_PARTY_NOTICES.md).

## Software Usage & Licensing

These technical resources are maintained by LucSys Robotics and are available free of charge for development, customization, integration, and commercial use, subject to applicable third-party license terms.

[Software use policy](SOFTWARE_USE_POLICY.md) explains access, modification, commercial reuse and redistribution. Hardware package selection does not restrict access to available authorized resources. Retain package-specific licenses and copyright notices; this policy does not replace them.

<a id="before-connecting-hardware"></a>

## Compatibility & Technical Support

Start with the [compatibility matrix](manuals/Compatibility_Matrix.md), [compute deployment](manuals/compute/README.md), [sensor setup](manuals/sensors/README.md) and [technical FAQ](FAQ.md). Reference source availability does not establish build, runtime or hardware verification, or factory preinstallation.

Match controller revision, firmware target, drive configuration, motors and encoders before use. Verify revision-specific voltage and pinout before connecting hardware. Commission with controlled movement and emergency-stop access; software zero velocity is not physical power isolation.

For [technical support and product configuration](https://shop.lucsysrobotics.com/), include the exact model, controller/firmware revision, OS/ROS version and redacted diagnostic logs. See [hardware and chassis troubleshooting](manuals/Hardware_Troubleshooting.md).

Maintained by LucSys Robotics.
