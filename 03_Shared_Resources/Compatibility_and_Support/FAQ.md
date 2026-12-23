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

The driver exposes odometry, IMU and voltage feedback as described in its [interfaces](../ROS2_Drivers/chassis-drivers/humble-20260903/README.md#interfaces). [Protocol IMU fields do not establish inclusion of a standalone IMU](#lsr550-imu-protocol). Odometry is not raw individual-wheel encoder counts. Software zero velocity is not physical power isolation, and a serial read timeout is not a motor-command watchdog. Match the delivered firmware's stop and disconnect behavior before operation.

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

No. Navigation to the charger, IR docking, charging IO, battery thresholds and cancellation each require matched hardware/firmware and validation. The supplied defaults are not confirmed for every LSR550 battery configuration. See [charging integration](../../02_Applications/Guides/Charging.md). The [configuration-specific LSR550 charging functionality](#lsr550-automatic-charging) is described separately; it does not qualify every source snapshot or hardware combination.

## How do I distinguish documentation from a verified function?

Check separate source, documentation, build, runtime and hardware evidence in the [validation definitions](Compatibility_Matrix.md#validation-labels). New application guides and static source checks do not establish a successful ROS build, vehicle test or factory installation. Historical tests remain limited to their exact artifact and environment.

## LSR550 configuration and operating questions

Unless a question states a broader or different scope, the hardware-specific answers below apply only to **LSR550 4WD, Premium Oscillating Axle Suspension, PRO package, Jetson Orin Nano Super 8GB**. The PRO/Ultra IMU rules, standard LSR550 environmental limits and LSEC130 station limits state their own scope.

<a id="lsr550-pro-ultra-imu"></a>

### Is an independent IMU included with LSR550 PRO or Ultra?

The PRO configuration does not include a standalone IMU as standard. The [H30 9-axis IMU](https://shop.lucsysrobotics.com/products/high-precision-ros-imu-inertial-navigation-sensor-module) is an **optional, separately purchased add-on**. Ultra **includes** a standalone IMU; this does not specify H30 for every Ultra variant. Standalone IMU inclusion for Standard and Basic is not established here.

These are LSR550 sales-package rules. **Premium Oscillating Axle Suspension** describes the chassis suspension; **PRO** describes the sales package. They are separate configuration dimensions.

<a id="lsr550-imu-protocol"></a>

### Do STM32 inertial-data fields mean that a standalone H30 is included?

No. Controller/protocol acceleration and angular-velocity fields are distinct from a separately installed IMU module. The existing [ROS 2 / STM32 communication guide](../Manuals/LucSys_ROS2_STM32_Communication_Guide.pdf) remains applicable within its documented interface scope. Those fields do not establish that an H30 is fitted, and the PRO hardware rule does not remove or redefine protocol fields.

<a id="lsr550-4wd-pro-equipment"></a>

### What is included with the LSR550 4WD Premium Oscillating Axle PRO with Orin Nano Super 8GB?

For this exact configuration:

| Equipment | Status |
|---|---|
| Jetson Orin Nano Super 8GB | Included |
| Wi-Fi | Included |
| M10P 360° 2D TOF LiDAR | Included; the model is **M10P**, not M10 |
| RGB-D depth camera intended for indoor use | Included |
| Standalone H30 9-axis IMU | Optional, separately purchased |
| Orbbec Gemini Pro depth camera | Optional upgrade |
| LSEC130 automatic charging kit | Optional |
| Wheel odometry and encoder feedback | Supported; this does not establish host access to four independent raw wheel counts |

See the [LSR550 4WD product](https://shop.lucsysrobotics.com/products/lsr550-4wd-ros-research-robot-platform) and [M10P on the multi-model LiDAR page](https://shop.lucsysrobotics.com/products/m10-n10-2d-tof-lidar-ros-robotics); select M10P. These equipment details do not automatically apply to independent suspension, Ackermann, 2WD, another computer or another package.

<a id="lsr550-depth-camera"></a>

### Can I use the standard depth camera outdoors or upgrade it?

For the specified 4WD Premium Oscillating Axle PRO configuration, the standard RGB-D depth camera is intended for **indoor use**. [Orbbec Gemini Pro](https://shop.lucsysrobotics.com/products/astra-pro-plus-gemini-pro-depth-cameras?variant=69709031833799) is an **optional upgrade** for outdoor perception applications, not the default camera. The camera upgrade does not provide weather protection for the complete robot or guarantee depth performance in every direct-sunlight condition.

<a id="lsr550-weather-protection"></a>

### Is the LSR550 waterproof or IP-rated?

The standard LSR550 research and education platform has **no rated IP protection and is not waterproof**. It is not an industrially certified environmental-protection chassis. Avoid rain, fog, dew, wet grass and conditions that may cause condensation.

Users may develop project-specific protective structures, but we do not promise an off-the-shelf official waterproof conversion kit. An individual sensor's environmental rating does not establish the same protection for the complete robot. This scope does not override separately certified products.

<a id="lsr550-dry-terrain"></a>

### Can the 4WD oscillating-axle platform operate on grass or uneven garden paths?

Its four-wheel drive, oscillating axle, tires and documented mechanical specifications can support assessment for **low-speed research and testing on dry grass or uneven paths**. This is not a published terrain-test result. No maximum grass height, mud capability, wet-ground traction or all-weather performance is established here. Assess the actual surface, obstacles, load and stability, and follow the [environmental limits](#lsr550-weather-protection).

<a id="lsr550-automatic-charging"></a>

### Does the specified LSR550 4WD PRO support automatic return and charging?

Yes, with the **optional LSEC130 kit and matched integration**. The LSR550 4WD Premium Oscillating Axle PRO with Jetson Orin Nano Super 8GB supports the same charging functions as the previously documented LSR550 2WD Standard + Orin Nano Super automatic-charging configuration: saving and updating the station pose, low-battery return using the map and navigation, station docking and automatic charging.

Operation requires a completed map, calibrated station pose, valid localization, a reachable return path, running navigation/charging programs and matched charging software and lower-level firmware. See the [current LSEC130 manuals and setup](../../01_Products/LSEC130/README.md).

This functional equivalence does not establish identical electrical interfaces, CAN messages, firmware versions, pins or thresholds. It does not transfer unrelated 2WD features, preinstallation or software-delivery arrangements to 4WD, nor extend charging compatibility to other LSR550 variants, LSR550A or LSR200Auto.

<a id="lsec130-dry-environment"></a>

### Can the LSEC130 charging station be installed outdoors?

The [LSEC130 charging station](https://shop.lucsysrobotics.com/products/lsec130-automatic-robot-charging-kit) has **no IP rating and is not waterproof**. Use it in a dry environment, without exposure to rain, mist, dew or condensation. **Unattended outdoor charging is not a supported operating scenario.** A rain shelter alone does not establish adequate moisture protection or safe charging conditions.

<a id="lsr550-estop-speed"></a>

### Does the specified 4WD PRO include an emergency-stop button or a safety speed limit?

The standard LSR550 4WD Premium Oscillating Axle PRO configuration does **not** include a physical emergency-stop button. Running speed is adjustable, but ordinary speed-command adjustment is not a non-bypassable low-level safety speed limit. Motor-enable state or a software stop command is not a physical or safety-certified emergency stop. Other models, including LSR550A, retain their own configuration-specific emergency-stop and electrical specifications.

<a id="lsr550-communication-loss"></a>

### Does the specified 4WD PRO stop automatically if communication is lost?

Communication-loss stopping can be implemented through **user development**. A validated communication-loss safety stop is not included as a confirmed standard feature of the LSR550 4WD Premium Oscillating Axle PRO configuration. Its default communication-timeout behavior remains unspecified here; do not assume that it either stops or continues moving. Verify behavior for the actual controller and firmware during controlled commissioning.

<a id="lsr550-voltage-current"></a>

### Can I read battery voltage, discharge current and charging current?

For the specified 4WD Premium Oscillating Axle PRO, battery-voltage feedback is supported; **battery discharge-current reading is not supported by the standard configuration**. Charging current and discharge current are different measurements.

The published ROS 2 charging source uses `PowerVoltage` (`std_msgs/Float32`), `robot_charging_flag` (`std_msgs/Bool`) and `robot_charging_current` (`std_msgs/Float32`), as listed in the [charging interface reference](../../02_Applications/Guides/Charging.md#separate-the-functions). A source-level charging-current interface is not evidence of discharge-current support. Source availability, actual hardware feedback and a tested factory configuration are separate evidence levels; the interface list alone does not establish the latter two.

<a id="lsr550-soc-display"></a>

### Can I monitor remaining battery capacity through a coulomb meter or ROS 2?

Battery voltage is available through the standard chassis feedback interface for this configuration. An **optional coulomb meter provides a real-time battery-level display**. This does not establish software-readable coulomb-meter SOC through ROS 2, CAN or UART. A voltage-derived estimate must not be presented as accurate BMS state of charge.

<a id="lsr550-diagnostics"></a>

### What temperature, fault and encoder feedback is available?

For the specified 4WD Premium Oscillating Axle PRO, the standard chassis telemetry interface does not provide the relevant temperature readings or detailed hardware fault codes. This does not mean that the Jetson system cannot read its CPU/GPU temperatures, or that motor-enable state cannot be read.

Wheel odometry and encoder feedback are supported. This does not establish upper-level access to four independent raw wheel encoder counts; use the documented interface for the delivered configuration.

<a id="lsr550-arm-payload"></a>

### Can I add a robot arm, and does a 25 kg payload allow a 25 kg arm?

Users may develop their own arm installation. The LSR550 4WD's **25 kg rated payload is not an allowable arm-mass rating**. Assess mounting position, reach, center of gravity, dynamic moments, structure and power together. No maximum arm weight, permitted reach or tipping/stability boundary is specified here.

For an integrated mobile manipulator, consider [LSR550A](https://shop.lucsysrobotics.com/products/mobile-robot-arm-platform-lsr550a). Its mounting structure and electrical specifications do not transfer to the ordinary LSR550 4WD.

<a id="lsr550-battery-un38"></a>

### What is the battery specification, and has this configuration’s battery passed UN38.3?

The standard battery specification remains **24 V, 6000 mAh (6 Ah), LiFePO4**. The battery used by the specified LSR550 4WD Premium Oscillating Axle PRO configuration has passed UN38.3 testing. This is a battery transport-test fact, not complete-robot certification, comprehensive safety certification or unconditional acceptance by every airline. No test-report number is specified here.

<a id="lsr550-charging-unconfirmed"></a>

### Which charging details still need configuration-specific evidence?

The following are not established for this exact configuration: whether charging requires whole-robot shutdown; whether Jetson stays powered; automatic undocking and task resumption after a full charge; minimum installation clearance; misalignment, foreign-object or moisture/ingress protection; the implementation of overtemperature and short-circuit protection; charging-system safety certification; and the enabled status of an active return-to-charge service.

The [current ROS 2 source notes](../../02_Applications/Guides/Charging.md#configuration-and-actual-source-flow) describe a `/set_charge` client while the corresponding server is commented out in the reference base driver. Client presence is not proof that the service is enabled on a delivered robot. Example offsets, voltage thresholds and source-level departure routines do not establish clearance, battery limits or autonomous task resumption for this configuration.
