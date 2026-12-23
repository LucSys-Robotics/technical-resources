# Hardware, software and resource compatibility

This matrix separates documented resource association from tested compatibility. A shared guide is maintained once; a link from a model page does not certify every configuration. Unknown means the supplied evidence does not establish the mapping. Check the delivered labels and configuration before choosing software.

## Model and controller resources

| Model resource entry | Existing firmware reference | Boundary |
|---|---|---|
| LSR100, LSR180, LSR200 | C63A / 20260127 | Use each model's target and drawing; wheel changes are not a calibration equivalence |
| LSR200Auto | LSR200 shared source reference | Does not establish charging hardware, docking or safety behavior |
| LSR280 | C63A / 20261013 | Do not substitute another C63A version solely by controller family |
| LSR300 | C63A / 20260127 | Select the model package and configuration in the existing index |
| LSR550 | C50C / 20261104 | Current common firmware reference; target, encoder, motor and TYPE must match |
| LSR550A | Its own V1 / V2 / V2.1 selectors | Do not substitute the LSR550 project; arm integration is version-specific |
| LSE550, LSV550 | C30D / 2.0 / GMR / 20260921 | GMR and exact controller/vehicle association matter |

Use the [existing model index](../../01_Products/README.md) for exact downloads and drawings. This table creates no new firmware mapping. LSR550's documented 2WD, 4WD, Ackermann, Mecanum and omni variants are distinct kinematics; a URDF or ROS model string does not configure the STM32. The C50C project contains `Diff_Car`, `4WD_Car`, `Akm_Car`, `Mec_Car` and `Omni_Car` targets. Suspension, motor, encoder and TYPE still require a configuration match.

The existing LSR550/LSR550A battery confirmation is 24 V / 6000 mAh / LiFePO4 for its stated scope. It is not evidence for a compute-board supply output, charger thresholds or current capacity. Other models do not inherit it.

The [configuration-specific charging FAQ](FAQ.md#lsr550-automatic-charging) records product functionality for LSR550 4WD Premium Oscillating Axle Suspension / PRO / Jetson Orin Nano Super 8GB with the optional LSEC130 kit, and LSR550 2WD Standard + Orin Nano Super with automatic charging. Functional equivalence does not establish identical firmware, CAN messages, pins or thresholds, and does not change the source-validation labels below. See the [PRO / Ultra IMU rules](FAQ.md#lsr550-pro-ultra-imu) separately from controller protocol fields.

## Compute and ROS evidence

| Supplied resource family | Identified environment | What is established | LucSys model / carrier mapping |
|---|---|---|---|
| Public chassis driver 20260903 | Ubuntu 22.04 / ROS 2 Humble | Public driver, message and serial packages; historical validation in its own record | Match controller protocol and configuration; no all-model guarantee |
| Orin workspace 20260903 | Directory identifies JP6.2; ROS 2 Humble source | Applications and launch/configuration evidence | Unknown for a specific delivered robot and carrier revision |
| Orin deployment manual V5.0 | Separate JP5.1.5 / ROS1 and JP6.2 / ROS2 routes | Deployment procedures; no system image supplied here | Carrier, Jetson module and storage must match |
| Raspberry Pi 5 workspace 20260903 | ROS 2 Humble; separate Docker guide describes Melodic and Humble environments | Source and container workflow evidence | Exact host/container image and robot mapping Unknown |
| Atlas, X5, X3 Humble workspaces | Platform-specific ROS 2 sources | Their package sets differ from Orin/Pi | OS image, accelerator ABI and delivered model mapping Unverified |
| X5 TROS extensions | Platform-specific perception packages | TROS dependencies; not generic Humble binaries | X5 integration only as evidenced; LucSys mapping Unknown |
| Foxy, Galactic and ROS 1 workspaces | Legacy distributions | Legacy; not this release's deployment target | Do not combine distributions in one workspace |

Source directories are not bootable images. No complete system image was available for integrity, privacy or recovery validation in this batch. Ubuntu/JetPack compatibility must be established for the selected board's release, not inferred from a ROS folder name. See [compute deployment](../Manuals/compute/README.md).

## Hardware-specific branches

| Resource | Dependency or limitation | Action |
|---|---|---|
| C50C default project | STM32F407VE; Keil ARM Compiler 5.06 update 7 | Reuse current download; check selected target |
| C50A / C50B / C50C | Motor IO changes between revisions | Never flash merely by chassis family |
| Hall, GMR, open-loop firmware | Different feedback/control assumptions | Special branch mappings remain Unknown; not interchangeable |
| Eight-drive Mecanum | Separate master/slave projects | Hold pending exact board/encoder/topology evidence |
| Legacy F103 / F405 / F407 branches | Different MCU and board combinations | Legacy branches; not automatic updates |
| WT Orin and WT Orin Super carriers | Revision-specific power, connector and GPIO details | Use exact carrier manual; not a universal Jetson wiring guide |
| 2D/3D LiDAR, depth/USB cameras, radar, GNSS | Driver model, architecture, transport and transforms | Follow [sensor selection](../Manuals/sensors/README.md); no model-wide default |

The firmware TYPE table uses identifiers such as R550PLUS, R680 and Mini. Those names are not new LucSys product mappings or Basic/Standard/Pro/Ultra definitions. [Firmware selection](Firmware_Selection.md) and [hardware troubleshooting](Hardware_Troubleshooting.md) preserve these boundaries.

## Validation labels

`SOURCE_AVAILABLE`: source was inspected; the availability column separately says whether it is included publicly. `DOCUMENTED`: an explanation/configuration exists. `BUILD_VERIFIED`: the exact artifact built in a recorded environment. `RUNTIME_VERIFIED`: the exact artifact executed with a recorded scenario. `HARDWARE_VERIFIED`: tested on the recorded hardware/configuration. Labels are not inferred from each other. Preinstallation is a separate fact, **Unknown** for the new application material.

The new application package has source and documentation, with static checks only. Build, runtime and hardware verification are not claimed. Historical chassis validation stays scoped to its original snapshot and environment. See the [function coverage table](../../02_Applications/README.md).

## Application-source snapshot scope

| Source group | Host/version evidence | Relationship to LucSys models | Verification |
|---|---|---|---|
| 33 newly prepared common application/support packages | Orin JetPack 6.2 / ROS 2 Humble snapshot 20260903 | Unknown unless separately documented; legacy car_mode names are not LucSys model identifiers | SOURCE_AVAILABLE, DOCUMENTED |
| wheeltec_bodyreader / wheeltec_bodymsg | X5 TROS Humble source snapshot 20260612 | Unknown; requires Horizon ai_msgs/perception pipeline | SOURCE_AVAILABLE, DOCUMENTED |
| autoware_wheeltec_interface | Orin Autoware source snapshot 20260903 | Unknown; Autoware API/vehicle integration required | SOURCE_AVAILABLE, DOCUMENTED |
| auto_relocalization | Previously prepared Humble package | Scan/map/frame contract required | SOURCE_AVAILABLE, DOCUMENTED |

All new application BUILD_VERIFIED, RUNTIME_VERIFIED, HARDWARE_VERIFIED and factory-preinstallation claims remain unestablished. Source lineage is not a hardware compatibility test. The [single shared catalog](../../02_Applications/README.md) holds package-level dependencies and configuration links. Existing chassis validation does not transfer to these applications.
