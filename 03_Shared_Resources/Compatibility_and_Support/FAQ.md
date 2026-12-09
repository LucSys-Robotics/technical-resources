# Development FAQ

[Browse by robot model](../../01_Products/README.md) · [Development Source](https://github.com/LucSys-Robotics/technical-resources/releases/tag/development-source-20261123) · [Technical Documentation](../Manuals/README.md)

## Is STM32 firmware source available?

Yes. Complete, configuration-specific Keil projects are directly downloadable from each [model resource page](../../01_Products/README.md). Select the controller, firmware version and chassis target before building. LSR550A V1/V2/V2.1 include chassis-side arm-command integration; separate arm-actuator firmware is outside those archives.

## What is included in the ROS 2 and model downloads?

The [Humble driver](../ROS2_Drivers/chassis-drivers/humble-20260903/README.md) includes the chassis driver, message definitions and serial dependency. [Model packages](../URDF_and_Mesh/README.md) contain URDF, meshes and display launch resources. These are separate downloads; they are not a complete navigation or sensor SDK. Install optional sensor/localization packages as described in the setup guide.

## Do I need to request the public packages by email?

No. Download the available public source, models and documents directly from the model page. Authorized development-resource access is free of additional software license fees and is not restricted by Basic, Standard, Pro or Ultra hardware packages. Availability of a particular image or drawing, hardware compatibility, preinstallation and custom services are separate matters. Retain each package’s terms; see the [software use policy](../../SOFTWARE_USE_POLICY.md).

## How do I build and select the firmware?

Use the [project-specific STM32 guides](../STM32_Firmware/README.md) and [Keil setup](../STM32_Firmware/build/README.md). Match controller revision, motors, encoders and the selected target. LSR200Auto shares the documented LSR200 source reference; that does not establish charging, docking or safety behavior for every configuration. LSR550A has its own version selector and must not use a substitute LSR550 project.

## Can I change motor PID settings or use my own computer?

PI/PID and encoder settings are in the matched STM32 project or motor driver; the ROS node does not supply universal gains. A computer with the stated ROS environment and a compatible serial interface can host the driver. Follow the [communication guide](../Manuals/LucSys_ROS2_STM32_Communication_Guide.pdf) and exact electrical drawing. Custom circuitry, firmware, sensor mounting and system validation remain project-specific engineering work.

## Where are wiring diagrams and CAD files?

Each model page links its available manuals and electrical references. [Controller schematics](../Electrical/controllers/README.md) and [controller CAD](../CAD/controllers/README.md) are revision-specific. A controller schematic or chassis drawing is not a complete robotic-arm wiring diagram; an arm/component CAD model is not a chassis top-plate engineering drawing. Check the stated scope rather than inferring missing connections or dimensions.

## What feedback and stop functions does the ROS driver provide?

The driver exposes odometry, IMU and voltage feedback as described in its [interfaces](../ROS2_Drivers/chassis-drivers/humble-20260903/README.md#interfaces). Odometry is not raw individual-wheel encoder counts. Software zero velocity is not physical power isolation, and a serial read timeout is not a motor-command watchdog. Match the delivered firmware's stop and disconnect behavior before operation.

## Where can I select and order a robot?

Open [Browse by Robot Model](../../01_Products/README.md) and use **Product Information & Ordering** for the verified product pages, hardware options and ordering information. Product options do not override the revision limits in a technical drawing or source project.

## Can I modify the software for my own commercial robot?

Yes, for materials LucSys is authorized to license under its [software use policy](../../SOFTWARE_USE_POLICY.md), including adaptation to your own hardware without an additional LucSys software licensing fee. Third-party terms and separate redistribution requirements remain applicable. Commercial use does not automatically grant public republication or resale rights for every model, SDK or source package.

## Does a higher hardware package unlock more source code?

Authorized development-resource access does not depend on Basic, Standard, Pro or Ultra. Hardware differences can change which applications can run, and source availability does not establish compatibility or factory installation. Use the [matrix](Compatibility_Matrix.md) and actual delivered configuration.

## Is the complete navigation, following and charging SDK included?

No. The existing public chassis packages provide the base interface. The [application index](../../02_Applications/README.md) now links 37 reviewed source packages, including shared bringup, mapping/navigation, following, charging and model integration. Covered application source may be redistributed under the Software Usage policy; independent SDK/weight restrictions and hardware dependencies still apply. This is a selected package collection, not a complete platform SDK.

## Where is the robot system image?

No complete, verifiable image was available in this batch, so no new image download or tested restore claim is offered. Use the [compute guides](../Manuals/compute/README.md) to identify board, OS, storage and recovery prerequisites. Deployment documentation is not an image or a preinstallation record.

## Does following identify and re-identify a particular person?

The inspected examples include LiDAR, visual, marker, line and radar targets. They do not establish identity-based re-identification after occlusion. See [following mechanisms and limits](../../02_Applications/Guides/Following.md).

## Does charging source prove automatic charging works on my robot?

No. Navigation to the charger, IR docking, charging IO, battery thresholds and cancellation each require matched hardware/firmware and validation. The supplied defaults are not confirmed for every LSR550 battery configuration. See [charging integration](../../02_Applications/Guides/Charging.md).

## How do I distinguish documentation from a verified function?

Check separate source, documentation, build, runtime and hardware evidence in the [validation definitions](Compatibility_Matrix.md#validation-labels). New application guides and static source checks do not establish a successful ROS build, vehicle test or factory installation. Historical tests remain limited to their exact artifact and environment.
