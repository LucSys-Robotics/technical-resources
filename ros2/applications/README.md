# ROS 2 applications and development resources

This collection includes **37 source packages**: the `auto_relocalization` plus **36 newly prepared application/support packages**. Each package retains its build metadata, interfaces and required lawful resources; external sensor SDKs, model weights and upstream frameworks are identified separately.

Start with [Quick Start](Quick_Start.md), [compatibility matrix](../../manuals/Compatibility_Matrix.md), [software policy](../../SOFTWARE_USE_POLICY.md) and [validation/change summary](Preparation_Changes.md). Common resources are maintained once here; model pages link to this collection without implying universal compatibility.

## Source catalog

All rows are `SOURCE_AVAILABLE` and `DOCUMENTED`. Build/runtime/hardware verification and factory preinstallation are not established by this preparation. Humble is the maintenance priority. The X5 TROS and Autoware adapters require their own matching environments.

| Package | Actual function | Source environment |
|---|---|---|
| [auto_relocalization](packages/auto_relocalization/README.md) | Scan-to-map initial pose estimation | Humble; reference package |
| [auto_recharge_ros2](packages/auto_recharge_ros2/README.md) | Nav2 return to a recorded charger pose, infrared docking handoff, charging feedback and filtered low-voltage return. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [autoware_wheeltec_interface](packages/autoware_wheeltec_interface/README.md) | Vehicle adapter between Autoware control/vehicle messages and the supplied chassis interfaces. | Orin Autoware / Humble source snapshot; Autoware API match required |
| [bodyreader_msg](packages/bodyreader_msg/README.md) | Body tracking message/service definitions used by sensor-specific applications. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [double_lidar_fusion](packages/double_lidar_fusion/README.md) | Merge two laser scans into a combined scan using the supplied frame/geometry assumptions. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [interfaces](packages/interfaces/README.md) | Custom service definitions for the large-model application. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [largemodel](packages/largemodel/README.md) | Cloud/multimodal model client and ROS action service connecting language decisions to navigation and robot actions. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [nav2_custom_behaviors](packages/nav2_custom_behaviors/README.md) | Nav2 backup behavior plugin with the supplied obstacle-related behavior implementation. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [nav2_gps_waypoint_follower](packages/nav2_gps_waypoint_follower/README.md) | GPS waypoint recording and interactive/logged waypoint navigation, EKF/navsat and mapviz launch examples. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [nav2_waypoint_cycle](packages/nav2_waypoint_cycle/README.md) | Publish and cycle selected navigation goal poses using the original goal/result interfaces. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [ollama_ros_chat](packages/ollama_ros_chat/README.md) | OpenAI-compatible ROS topic and service chat clients, with model selection/history settings. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [ollama_ros_msgs](packages/ollama_ros_msgs/README.md) | Chat service definition for the Ollama-compatible ROS wrapper. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [road_network_planner](packages/road_network_planner/README.md) | RViz point-based road-network editing, GeoJSON persistence, graph route selection and Nav2 execution with costmap checks. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [simple_follower_ros2](packages/simple_follower_ros2/README.md) | LiDAR, visual/color, ArUco, line and radar target trackers/followers, including HSV adjustment. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [turn_on_wheeltec_robot](packages/turn_on_wheeltec_robot/README.md) | Original Position message, launch/configuration compatibility layer; reuses the existing public LucSys chassis driver and IMU processor. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [ultralytics_ros2](packages/ultralytics_ros2/README.md) | Camera-image detection wrapper producing ROS detection results using Ultralytics. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_bodymsg](packages/wheeltec_bodymsg/README.md) | Body-posture event message used by the X5 perception adapter. | X5 TROS / Humble source snapshot; cross-platform Unverified |
| [wheeltec_bodyreader](packages/wheeltec_bodyreader/README.md) | Horizon perception-target postprocessing for body posture/fall events and associated motion outputs. | X5 TROS / Humble source snapshot; cross-platform Unverified |
| [wheeltec_cartographer](packages/wheeltec_cartographer/README.md) | Cartographer 2D/3D mapping and asset-writing launch/configuration examples. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_dual_rtk_driver](packages/wheeltec_dual_rtk_driver/README.md) | Serial dual-RTK parsing and publication with coordinate/heading conversion. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_gps_driver](packages/wheeltec_gps_driver/README.md) | NMEA/u-blox/dual-RTK launch integration, GPS path display and mapviz configuration. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_jetracer](packages/wheeltec_jetracer/README.md) | Jetson visual road-following and laser/detection integration examples. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_jetracer_msg](packages/wheeltec_jetracer_msg/README.md) | Detection information schema for the Jetson driving examples. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_joy](packages/wheeltec_joy/README.md) | Joystick-to-velocity ROS node and launch integration. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_mic_msg](packages/wheeltec_mic_msg/README.md) | Microphone/voice service and message schemas. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_multi](packages/wheeltec_multi/README.md) | Leader/follower formation and obstacle-related follower nodes with original TF/network assumptions. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_nav2](packages/wheeltec_nav2/README.md) | Saved-map localization, Nav2 bringup, mapping integration, parameter sets and waypoint/relocalization launch resources. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_path_follow](packages/wheeltec_path_follow/README.md) | Record a path and follow it with pure-pursuit or Nav2-based execution branches. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_radar](packages/wheeltec_radar/README.md) | Serial/network radar nodes and conversion helpers for radar-assisted tracking. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_robot_kcf](packages/wheeltec_robot_kcf/README.md) | KCF/FHOG visual target tracking and original tracking/controller wrappers. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_robot_keyboard](packages/wheeltec_robot_keyboard/README.md) | Keyboard velocity command interface. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_robot_rrt](packages/wheeltec_robot_rrt/README.md) | RRT frontier exploration, filtering/assignment, navigation integration and color-box behavior/action examples. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_robot_rtab](packages/wheeltec_robot_rtab/README.md) | RTAB-Map RGB-D mapping/localization launch integration. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_rrt_msg](packages/wheeltec_rrt_msg/README.md) | RRT/behavior action and message definitions. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_rviz2](packages/wheeltec_rviz2/README.md) | RViz configurations and launch entry points for the supplied application families. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_slam_toolbox](packages/wheeltec_slam_toolbox/README.md) | SLAM Toolbox launch/configuration resources and a small ROS example node. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |
| [wheeltec_ultrasonic](packages/wheeltec_ultrasonic/README.md) | Ultrasonic enumeration, point-cloud conversion and rear-range ROS nodes. | ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903 |

## Guides and external resources

- [Mapping, localization, navigation and exploration](Mapping_Navigation.md): Cartographer/SLAM Toolbox/RTAB-Map wrappers, Nav2 bringup, waypoint and RRT resources.
- [Paths, road networks, GNSS and formation](Paths_GNSS_Multi_Robot.md).
- [Following and visual tracking](Following.md).
- [Automatic charging reference source](Charging.md).
- [Perception, voice and model integration](Perception_Interaction.md).
- [Advanced platform resources](Advanced_Resources.md) and [developer tools](Developer_Tools.md).

The upstream SLAM/Nav2/Autoware stacks are not duplicated here. Use matched official distributions and retain their licenses. GMapping with explicit noncommercial terms remains excluded pending authority clarification. Proprietary microphone/bodyreader/TTS SDKs, unapproved weights and legacy ROS 1/Foxy/Galactic collections remain outside this source delivery. A missing hardware test alone is not a reason to withhold the included reference applications.

## Download and layout

Use the repository source checkout or GitHub's repository ZIP . Application packages are under `ros2/applications/packages/`; each appears once. Application source is maintained once in this directory. Existing firmware, chassis-driver, model and manual download entries remain unchanged. Build only selected packages plus their dependencies, not every platform example together.
