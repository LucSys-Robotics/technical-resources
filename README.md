# LucSys Robotics — Technical Resources

Use this repository for development resources, interfaces, integration and troubleshooting. Product specifications, sales configurations and purchasing information are maintained in the [LucSys Robotics store](https://shop.lucsysrobotics.com/).

Find your robot first, then select the matching firmware, drivers, models and development guides. Shared source is maintained once; product pages bring together the resources for each platform.

## Browse by Product

| Product | Main technical resource page |
|---|---|
| LSR100 | [LSR100 technical resources](01_Products/LSR100/README.md) |
| LSR180 | [LSR180 technical resources](01_Products/LSR180/README.md) |
| LSR200 | [LSR200 technical resources](01_Products/LSR200/README.md) |
| LSR200Auto | [LSR200Auto technical resources](01_Products/LSR200Auto/README.md) |
| LSR280 | [LSR280 technical resources](01_Products/LSR280/README.md) |
| LSR300 | [LSR300 technical resources](01_Products/LSR300/README.md) |
| LSR550 | [LSR550 technical resources](01_Products/LSR550/README.md) |
| LSR550A | [LSR550A technical resources](01_Products/LSR550A/README.md) |
| LSE550 | [LSE550 technical resources](01_Products/LSE550/README.md) |
| LSV550 | [LSV550 technical resources](01_Products/LSV550/README.md) |
| LSR3 Tracked | [LSR3 Tracked technical resources](01_Products/LSR3-Tracked/README.md) |
| LSIP570 / LSIP870 | [Inverted pendulum technical resources](01_Products/LSIP570_LSIP870/README.md) |
| LSEC130 | [Automatic charging system](01_Products/LSEC130/README.md) |

## Browse by Function

Reference development source, not a universal compatibility or factory-installation list.

| Function | Guides, packages and requirements |
|---|---|
| SLAM & Mapping | [Explore resources](02_Applications/README.md#slam--mapping) |
| Localization & Navigation | [Explore resources](02_Applications/README.md#localization--navigation) |
| Automatic Charging | [Explore resources](02_Applications/README.md#automatic-charging) |
| Target Following & Tracking | [Explore resources](02_Applications/README.md#target-following--tracking) |
| Path Planning & GNSS | [Explore resources](02_Applications/README.md#path-planning--gnss) |
| Multi-Robot Systems | [Explore resources](02_Applications/README.md#multi-robot-systems) |
| AI & Perception | [Explore resources](02_Applications/README.md#ai--perception) |
| Voice & LLM Integration | [Explore resources](02_Applications/README.md#voice--llm-integration) |
| Developer Tools | [Explore resources](02_Applications/README.md#developer-tools) |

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
| STM32 firmware | [Controller and model projects](03_Shared_Resources/STM32_Firmware/README.md) | [Firmware selection](03_Shared_Resources/Compatibility_and_Support/Firmware_Selection.md) |
| ROS 2 drivers | [Humble chassis driver](03_Shared_Resources/ROS2_Drivers/chassis-drivers/humble-20260903/README.md) | [Versioned development release](https://github.com/LucSys-Robotics/technical-resources/releases/tag/development-source-20261123) |
| ROS 2 applications | [37 application and support packages](02_Applications/README.md) | [Quick Start and workspace integration](02_Applications/Guides/Quick_Start.md) |
| URDF & robot models | [Configuration index and RViz preview](03_Shared_Resources/URDF_and_Mesh/README.md) | [Model downloads](03_Shared_Resources/URDF_and_Mesh/README.md) |
| Electrical & wiring | [Controller revisions](03_Shared_Resources/Electrical/controllers/README.md) | [Model-specific references](01_Products/README.md) |
| CAD & mechanical | [Controller CAD](03_Shared_Resources/CAD/controllers/README.md) | [LSR3 mechanical resources](01_Products/LSR3-Tracked/README.md#07-cad--mechanical) · [LSR550A arm STEP](01_Products/LSR550A/CAD/LSR550A_Robotic_Arm.step) |
| Technical manuals | [Manual library](03_Shared_Resources/Manuals/README.md) | [Hardware overview](03_Shared_Resources/Compatibility_and_Support/Hardware_and_System_Overview.md) · [Troubleshooting](03_Shared_Resources/Compatibility_and_Support/Hardware_Troubleshooting.md) |

[Direct downloads by model](01_Products/README.md) link directly to maintained files and existing versioned Releases. Original resource paths remain available during the storefront link transition; maintain new content only in the numbered directories.

LSR3 Tracked [STM32 tutorials](01_Products/LSR3-Tracked/tutorials/STM32-Basics) are peripheral learning examples, not vehicle firmware. [Third-party notices](THIRD_PARTY_NOTICES.md).

## Software Usage & Licensing

These technical resources are maintained by LucSys Robotics and are available free of charge for development, customization, integration, and commercial use, subject to applicable third-party license terms.

[Software use policy](SOFTWARE_USE_POLICY.md) explains access, modification, commercial reuse and redistribution. Hardware package selection does not restrict access to available authorized resources. Retain package-specific licenses and copyright notices; this policy does not replace them.

<a id="before-connecting-hardware"></a>

## Compatibility & Technical Support

Start with the [compatibility matrix](03_Shared_Resources/Compatibility_and_Support/Compatibility_Matrix.md), [compute deployment](03_Shared_Resources/Manuals/compute/README.md), [sensor setup](03_Shared_Resources/Manuals/sensors/README.md) and [technical FAQ](03_Shared_Resources/Compatibility_and_Support/FAQ.md). Reference source availability does not establish build, runtime or hardware verification, or factory preinstallation.

Match controller revision, firmware target, drive configuration, motors and encoders before use. Verify revision-specific voltage and pinout before connecting hardware. Commission with controlled movement and emergency-stop access; software zero velocity is not physical power isolation.

For [technical support and product configuration](https://shop.lucsysrobotics.com/), include the exact model, controller/firmware revision, OS/ROS version and redacted diagnostic logs. See [hardware and chassis troubleshooting](03_Shared_Resources/Compatibility_and_Support/Hardware_Troubleshooting.md).

Maintained by LucSys Robotics.

## Directory transition

The numbered directories contain the maintained resources. Older paths are frozen compatibility copies during the Shopify link cutover; they are not a second maintained release. Use the numbered paths for new integrations. Existing versioned Release URLs remain unchanged.

Build only the selected packages and their dependencies in a separate ROS workspace as described in the [integration Quick Start](02_Applications/Guides/Quick_Start.md). Do not build a workspace containing both legacy and maintained copies of the same package.
