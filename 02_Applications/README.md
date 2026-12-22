<a id="browse-by-application"></a>

# ROS 2 applications and development resources

This collection includes **37 source packages**: `auto_relocalization` and 36 other application/support packages. Each package retains its build metadata, interfaces and required lawful resources; external sensor SDKs, model weights and upstream frameworks are identified separately.

Start with [Quick Start](Guides/Quick_Start.md), [compatibility matrix](../03_Shared_Resources/Compatibility_and_Support/Compatibility_Matrix.md), [software policy](../SOFTWARE_USE_POLICY.md) and [validation/change summary](Guides/Preparation_Changes.md). Common resources are maintained once here; model pages link to this collection without implying universal compatibility.

## Browse by Function

All included packages are `SOURCE_AVAILABLE` and `DOCUMENTED`; no build/runtime/hardware verification or preinstallation is implied. Environment and hardware below are integration requirements from the package guides, not a robot compatibility matrix.

### SLAM & Mapping

| Function resources | Details |
|---|---|
| Documentation / usage | [SLAM & Mapping guide](Guides/Mapping_Navigation.md) |
| Related packages / source | [wheeltec_cartographer](Packages/wheeltec_cartographer) · [wheeltec_slam_toolbox](Packages/wheeltec_slam_toolbox) · [wheeltec_robot_rtab](Packages/wheeltec_robot_rtab) · [wheeltec_robot_rrt](Packages/wheeltec_robot_rrt) · [wheeltec_rrt_msg](Packages/wheeltec_rrt_msg) |
| Required environment | Humble; matched Cartographer, SLAM Toolbox, RTAB-Map or exploration dependencies |
| Hardware dependencies | Matching LiDAR or RGB-D camera, TF and odometry for the selected mapping path |
| Validation status | `SOURCE_AVAILABLE`, `DOCUMENTED` |

### Localization & Navigation

| Function resources | Details |
|---|---|
| Documentation / usage | [Localization & Navigation guide](Guides/Mapping_Navigation.md) |
| Related packages / source | [wheeltec_nav2](Packages/wheeltec_nav2) · [auto_relocalization](Packages/auto_relocalization) · [nav2_custom_behaviors](Packages/nav2_custom_behaviors) · [nav2_waypoint_cycle](Packages/nav2_waypoint_cycle) |
| Required environment | Humble; Nav2 and selected localization dependencies |
| Hardware dependencies | Map, matched scan/TF/odometry and working chassis interface |
| Validation status | `SOURCE_AVAILABLE`, `DOCUMENTED` |

### Automatic Charging

| Function resources | Details |
|---|---|
| Documentation / usage | [Automatic Charging guide](Guides/Charging.md) |
| Related packages / source | [auto_recharge_ros2](Packages/auto_recharge_ros2) |
| Required environment | Humble; Nav2 and matching chassis/charging integration |
| Hardware dependencies | Charger pose, infrared docking/charging feedback and matching lower controller/firmware; see guide limitations |
| Validation status | `SOURCE_AVAILABLE`, `DOCUMENTED` |

### Target Following & Tracking

| Function resources | Details |
|---|---|
| Documentation / usage | [Target Following & Tracking guide](Guides/Following.md) |
| Related packages / source | [simple_follower_ros2](Packages/simple_follower_ros2) · [wheeltec_robot_kcf](Packages/wheeltec_robot_kcf) · [wheeltec_radar](Packages/wheeltec_radar) |
| Required environment | Humble; tracker-specific ROS/OpenCV/radar dependencies |
| Hardware dependencies | Matching LiDAR, camera or radar inputs; target tracking is not identity recognition |
| Validation status | `SOURCE_AVAILABLE`, `DOCUMENTED` |

### Path Planning & GNSS

| Function resources | Details |
|---|---|
| Documentation / usage | [Path Planning & GNSS guide](Guides/Paths_GNSS_Multi_Robot.md) |
| Related packages / source | [wheeltec_path_follow](Packages/wheeltec_path_follow) · [road_network_planner](Packages/road_network_planner) · [nav2_gps_waypoint_follower](Packages/nav2_gps_waypoint_follower) · [wheeltec_gps_driver](Packages/wheeltec_gps_driver) · [wheeltec_dual_rtk_driver](Packages/wheeltec_dual_rtk_driver) · [autoware_wheeltec_interface](Packages/autoware_wheeltec_interface) |
| Required environment | Humble; Nav2; GNSS/navsat or matching Autoware API where selected |
| Hardware dependencies | Working navigation inputs; GNSS/RTK receiver and heading/frame setup for GNSS branches |
| Validation status | `SOURCE_AVAILABLE`, `DOCUMENTED` |

### Multi-Robot Systems

| Function resources | Details |
|---|---|
| Documentation / usage | [Multi-Robot Systems guide](Guides/Paths_GNSS_Multi_Robot.md) |
| Related packages / source | [wheeltec_multi](Packages/wheeltec_multi) |
| Required environment | Humble; matching network/TF setup |
| Hardware dependencies | Multiple configured robots with compatible motion/feedback and network links |
| Validation status | `SOURCE_AVAILABLE`, `DOCUMENTED` |

### AI & Perception

| Function resources | Details |
|---|---|
| Documentation / usage | [AI & Perception guide](Guides/Perception_Interaction.md) |
| Related packages / source | [ultralytics_ros2](Packages/ultralytics_ros2) · [wheeltec_bodyreader](Packages/wheeltec_bodyreader) · [wheeltec_bodymsg](Packages/wheeltec_bodymsg) · [bodyreader_msg](Packages/bodyreader_msg) · [wheeltec_jetracer](Packages/wheeltec_jetracer) · [wheeltec_jetracer_msg](Packages/wheeltec_jetracer_msg) |
| Required environment | Humble/Orin examples; bodyreader requires X5 TROS; external runtimes and weights |
| Hardware dependencies | Matching camera/perception stream; architecture-specific hardware and third-party SDKs where required |
| Validation status | `SOURCE_AVAILABLE`, `DOCUMENTED` |

### Voice & LLM Integration

| Function resources | Details |
|---|---|
| Documentation / usage | [Voice & LLM Integration guide](Guides/Perception_Interaction.md) |
| Related packages / source | [largemodel](Packages/largemodel) · [interfaces](Packages/interfaces) · [ollama_ros_chat](Packages/ollama_ros_chat) · [ollama_ros_msgs](Packages/ollama_ros_msgs) · [wheeltec_mic_msg](Packages/wheeltec_mic_msg) |
| Required environment | Humble; configured external model/service runtime; microphone definitions are not a bundled voice SDK |
| Hardware dependencies | Audio hardware only for audio paths; external credentials/models/SDKs supplied separately |
| Validation status | `SOURCE_AVAILABLE`, `DOCUMENTED` |

### Developer Tools

| Function resources | Details |
|---|---|
| Documentation / usage | [Developer Tools guide](Guides/Developer_Tools.md) |
| Related packages / source | [wheeltec_rviz2](Packages/wheeltec_rviz2) · [wheeltec_joy](Packages/wheeltec_joy) · [wheeltec_robot_keyboard](Packages/wheeltec_robot_keyboard) · [turn_on_wheeltec_robot](Packages/turn_on_wheeltec_robot) · [double_lidar_fusion](Packages/double_lidar_fusion) · [wheeltec_ultrasonic](Packages/wheeltec_ultrasonic) |
| Required environment | Humble; matching chassis, RViz and sensor dependencies |
| Hardware dependencies | Selected input devices/sensors and calibrated TF; bridge package reuses existing driver |
| Validation status | `SOURCE_AVAILABLE`, `DOCUMENTED` |

## Source catalog

All rows are `SOURCE_AVAILABLE` and `DOCUMENTED`. Build/runtime/hardware verification and factory preinstallation are not established by this preparation. Humble is the maintenance priority. The X5 TROS and Autoware adapters require their own matching environments.

| Package | Actual function | Source environment |
|---|---|---|
| [auto_relocalization](Packages/auto_relocalization/README.md) | Scan-to-map initial pose estimation | Humble; reference package |
| [auto_recharge_ros2](Packages/auto_recharge_ros2/README.md) | Nav2 return to a recorded charger pose, infrared docking handoff, charging feedback and filtered low-voltage return. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [autoware_wheeltec_interface](Packages/autoware_wheeltec_interface/README.md) | Vehicle adapter between Autoware control/vehicle messages and the supplied chassis interfaces. | Orin Autoware / Humble source snapshot; Autoware API match required |
| [bodyreader_msg](Packages/bodyreader_msg/README.md) | Body tracking message/service definitions used by sensor-specific applications. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [double_lidar_fusion](Packages/double_lidar_fusion/README.md) | Merge two laser scans into a combined scan using the supplied frame/geometry assumptions. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [interfaces](Packages/interfaces/README.md) | Custom service definitions for the large-model application. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [largemodel](Packages/largemodel/README.md) | Cloud/multimodal model client and ROS action service connecting language decisions to navigation and robot actions. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [nav2_custom_behaviors](Packages/nav2_custom_behaviors/README.md) | Nav2 backup behavior plugin with the supplied obstacle-related behavior implementation. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [nav2_gps_waypoint_follower](Packages/nav2_gps_waypoint_follower/README.md) | GPS waypoint recording and interactive/logged waypoint navigation, EKF/navsat and mapviz launch examples. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [nav2_waypoint_cycle](Packages/nav2_waypoint_cycle/README.md) | Publish and cycle selected navigation goal poses using the original goal/result interfaces. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [ollama_ros_chat](Packages/ollama_ros_chat/README.md) | OpenAI-compatible ROS topic and service chat clients, with model selection/history settings. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [ollama_ros_msgs](Packages/ollama_ros_msgs/README.md) | Chat service definition for the Ollama-compatible ROS wrapper. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [road_network_planner](Packages/road_network_planner/README.md) | RViz point-based road-network editing, GeoJSON persistence, graph route selection and Nav2 execution with costmap checks. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [simple_follower_ros2](Packages/simple_follower_ros2/README.md) | LiDAR, visual/color, ArUco, line and radar target trackers/followers, including HSV adjustment. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [turn_on_wheeltec_robot](Packages/turn_on_wheeltec_robot/README.md) | Original Position message, launch/configuration compatibility layer; reuses the existing public LucSys chassis driver and IMU processor. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [ultralytics_ros2](Packages/ultralytics_ros2/README.md) | Camera-image detection wrapper producing ROS detection results using Ultralytics. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_bodymsg](Packages/wheeltec_bodymsg/README.md) | Body-posture event message used by the X5 perception adapter. | X5 TROS / Humble source snapshot; cross-platform Unverified |
| [wheeltec_bodyreader](Packages/wheeltec_bodyreader/README.md) | Horizon perception-target postprocessing for body posture/fall events and associated motion outputs. | X5 TROS / Humble source snapshot; cross-platform Unverified |
| [wheeltec_cartographer](Packages/wheeltec_cartographer/README.md) | Cartographer 2D/3D mapping and asset-writing launch/configuration examples. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_dual_rtk_driver](Packages/wheeltec_dual_rtk_driver/README.md) | Serial dual-RTK parsing and publication with coordinate/heading conversion. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_gps_driver](Packages/wheeltec_gps_driver/README.md) | NMEA/u-blox/dual-RTK launch integration, GPS path display and mapviz configuration. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_jetracer](Packages/wheeltec_jetracer/README.md) | Jetson visual road-following and laser/detection integration examples. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_jetracer_msg](Packages/wheeltec_jetracer_msg/README.md) | Detection information schema for the Jetson driving examples. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_joy](Packages/wheeltec_joy/README.md) | Joystick-to-velocity ROS node and launch integration. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_mic_msg](Packages/wheeltec_mic_msg/README.md) | Microphone/voice service and message schemas. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_multi](Packages/wheeltec_multi/README.md) | Leader/follower formation and obstacle-related follower nodes with original TF/network assumptions. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_nav2](Packages/wheeltec_nav2/README.md) | Saved-map localization, Nav2 bringup, mapping integration, parameter sets and waypoint/relocalization launch resources. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_path_follow](Packages/wheeltec_path_follow/README.md) | Record a path and follow it with pure-pursuit or Nav2-based execution branches. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_radar](Packages/wheeltec_radar/README.md) | Serial/network radar nodes and conversion helpers for radar-assisted tracking. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_robot_kcf](Packages/wheeltec_robot_kcf/README.md) | KCF/FHOG visual target tracking and original tracking/controller wrappers. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_robot_keyboard](Packages/wheeltec_robot_keyboard/README.md) | Keyboard velocity command interface. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_robot_rrt](Packages/wheeltec_robot_rrt/README.md) | RRT frontier exploration, filtering/assignment, navigation integration and color-box behavior/action examples. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_robot_rtab](Packages/wheeltec_robot_rtab/README.md) | RTAB-Map RGB-D mapping/localization launch integration. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_rrt_msg](Packages/wheeltec_rrt_msg/README.md) | RRT/behavior action and message definitions. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_rviz2](Packages/wheeltec_rviz2/README.md) | RViz configurations and launch entry points for the supplied application families. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_slam_toolbox](Packages/wheeltec_slam_toolbox/README.md) | SLAM Toolbox launch/configuration resources and a small ROS example node. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_ultrasonic](Packages/wheeltec_ultrasonic/README.md) | Ultrasonic enumeration, point-cloud conversion and rear-range ROS nodes. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |

## Guides and external resources

- [Mapping, localization, navigation and exploration](Guides/Mapping_Navigation.md): Cartographer/SLAM Toolbox/RTAB-Map wrappers, Nav2 bringup, waypoint and RRT resources.
- [Paths, road networks, GNSS and formation](Guides/Paths_GNSS_Multi_Robot.md).
- [Following and visual tracking](Guides/Following.md).
- [Automatic charging reference source](Guides/Charging.md).
- [Perception, voice and model integration](Guides/Perception_Interaction.md).
- [Advanced platform resources](Guides/Advanced_Resources.md) and [developer tools](Guides/Developer_Tools.md).

The upstream SLAM/Nav2/Autoware stacks are not duplicated here. Use matched official distributions and retain their licenses. GMapping with explicit noncommercial terms remains excluded pending authority clarification. Proprietary microphone/bodyreader/TTS SDKs, unapproved weights and legacy ROS 1/Foxy/Galactic collections remain outside this source delivery. A missing hardware test alone is not a reason to withhold the included reference applications.

## Download and layout

[Clone the repository](https://github.com/LucSys-Robotics/technical-resources) or [download its source ZIP](https://github.com/LucSys-Robotics/technical-resources/archive/refs/heads/main.zip), then follow [Quick Start workspace integration](Guides/Quick_Start.md). Application packages are under `02_Applications/Packages/`; each appears once. Application source is maintained once in this directory. Existing firmware, chassis-driver, model and manual download entries remain unchanged. Build only selected packages plus their dependencies, not every platform example together.

## LSEC130 board and firmware documentation

[LSEC130 automatic charging system](../01_Products/LSEC130/README.md) provides board-specific documentation, ROS 1 source and links to the existing ROS 2 implementation. No additional chassis compatibility is inferred.
