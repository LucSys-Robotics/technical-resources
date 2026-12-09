# Technical changes and validation

Technical update: 2026-12-08. The collection contains 37 packages, including the relocalization package. 36 additional packages retain the reviewed source structure, interfaces, launch/configuration and lawful resources.

## Validation scope

- Static source, interface and configuration consistency checks were completed. Technical changes are listed below; no ROS runtime or hardware validation is implied.
- 12 new Python packaging manifests were evaluated through a review-only setup capture. Installed inputs and entrypoint callables exist. Explicit CMake source/install-directory paths were checked. This is not ROS compilation or application execution.
- Chinese comments/developer documentation were translated. Runtime strings/prompts and all original motion/calibration/threshold values remain unchanged except documented credential/path overrides. Three non-UTF-8 source files were converted to UTF-8 without changing executable meaning.
- Existing auto_relocalization validation is retained in its package. Existing chassis tests do not transfer to applications.
- Host clang++ C++14 object compilation succeeded for the standalone KCF PID and RRT Mersenne Twister translation units. No compiled binary is distributed; this is not a ROS package build or runtime test.
- ROS/colcon build, ament lint, runtime, simulation and hardware tests were not performed: the local host lacks the matching ROS environment and test hardware. No large test environment was provisioned.

Only SOURCE_AVAILABLE and DOCUMENTED apply to new applications. BUILD_VERIFIED, RUNTIME_VERIFIED, HARDWARE_VERIFIED and factory preinstallation remain unestablished.

## Technical modifications — 2026-12-08

| File | Change |
|---|---|
| `turn_on_wheeltec_robot/CMakeLists.txt` | Reuse existing public chassis implementation; retain original Position interface and bringup resources |
| `turn_on_wheeltec_robot/launch/base_serial.launch.py` | Use existing public chassis executable; parameters unchanged |
| `turn_on_wheeltec_robot/launch/imu_processor.launch.py` | Reuse existing public IMU processor |
| `turn_on_wheeltec_robot/launch/robot_mode_description.launch.py` | Do not resolve absent external URDF when model publication is explicitly disabled |
| `auto_recharge_ros2/setup.py` | Install unchanged charger configuration templates |
| `auto_recharge_ros2/auto_recharge_ros2/auto_recharger.py` | Allow explicit writable configuration paths; preserve original defaults and charging thresholds |
| `road_network_planner/CMakeLists.txt` | Install Python module and map resources |
| `road_network_planner/scripts/manual_network_editor.py` | Use writable configurable road-network location; no graph or planning changes |
| `nav2_gps_waypoint_follower/launch/mapviz.launch.py` | Correct installed package lookup |
| `wheeltec_gps_driver/launch/mapviz.launch.py` | Restore missing list separator; retain all three nodes and coordinates |
| `wheeltec_multi/package.xml` | Remove nonexistent unused interface dependency; actual Position interface retained |
| `wheeltec_path_follow/package.xml` | Remove nonexistent unused interface dependency; actual Position interface retained |
| `wheeltec_multi/cmd.py` | Exclude uninstalled remote SSH convenience utility with embedded credentials; ROS formation nodes retained |
| `largemodel/config/model_config.yaml` | Remove embedded cloud authentication/config identity values; user-owned environment variables required |
| `largemodel/largemodel/utils/large_model_interface.py` | Load cloud credentials from environment; no credentials included |
| `largemodel/resources_file/image.png` | Exclude deployment-specific image; vision example requires user-supplied image |
| `ollama_ros_chat/config/ollama_params.yaml` | Replace configuration auth fields with local-only placeholder; environment override for authenticated endpoints |
| `ollama_ros_chat/ollama_ros_chat/ollama_service.py` | Allow cloud authentication without putting credentials in ROS YAML |
| `ollama_ros_chat/ollama_ros_chat/ollama_topic_server.py` | Allow cloud authentication without putting credentials in ROS YAML |
| `wheeltec_jetracer/setup.py` | Remove nonexistent utility entrypoint; install launch file in discoverable launch directory |
| `auto_recharge_ros2/package.xml` | Declare directly imported/build-required dependencies; optional external launch backends documented separately |
| `autoware_wheeltec_interface/package.xml` | Declare directly imported/build-required dependencies; optional external launch backends documented separately |
| `bodyreader_msg/package.xml` | Declare directly imported/build-required dependencies; optional external launch backends documented separately |
| `double_lidar_fusion/package.xml` | Declare directly imported/build-required dependencies; optional external launch backends documented separately |
| `largemodel/package.xml` | Declare directly imported/build-required dependencies; optional external launch backends documented separately |
| `nav2_gps_waypoint_follower/package.xml` | Declare directly imported/build-required dependencies; optional external launch backends documented separately |
| `ollama_ros_chat/package.xml` | Declare directly imported/build-required dependencies; optional external launch backends documented separately |
| `road_network_planner/package.xml` | Declare directly imported/build-required dependencies; optional external launch backends documented separately |
| `simple_follower_ros2/package.xml` | Declare directly imported/build-required dependencies; optional external launch backends documented separately |
| `turn_on_wheeltec_robot/package.xml` | Declare directly imported/build-required dependencies; optional external launch backends documented separately |
| `ultralytics_ros2/package.xml` | Declare directly imported/build-required dependencies; optional external launch backends documented separately |
| `wheeltec_cartographer/package.xml` | Declare directly imported/build-required dependencies; optional external launch backends documented separately |
| `wheeltec_dual_rtk_driver/package.xml` | Declare directly imported/build-required dependencies; optional external launch backends documented separately |
| `wheeltec_gps_driver/package.xml` | Declare directly imported/build-required dependencies; optional external launch backends documented separately |
| `wheeltec_jetracer/package.xml` | Declare directly imported/build-required dependencies; optional external launch backends documented separately |
| `wheeltec_joy/package.xml` | Declare directly imported/build-required dependencies; optional external launch backends documented separately |
| `wheeltec_multi/package.xml` | Declare directly imported/build-required dependencies; optional external launch backends documented separately |
| `wheeltec_nav2/package.xml` | Declare directly imported/build-required dependencies; optional external launch backends documented separately |
| `wheeltec_path_follow/package.xml` | Declare directly imported/build-required dependencies; optional external launch backends documented separately |
| `wheeltec_radar/package.xml` | Declare directly imported/build-required dependencies; optional external launch backends documented separately |
| `wheeltec_robot_kcf/package.xml` | Declare directly imported/build-required dependencies; optional external launch backends documented separately |
| `wheeltec_robot_keyboard/package.xml` | Declare directly imported/build-required dependencies; optional external launch backends documented separately |
| `wheeltec_robot_rrt/package.xml` | Declare directly imported/build-required dependencies; optional external launch backends documented separately |
| `wheeltec_robot_rtab/package.xml` | Declare directly imported/build-required dependencies; optional external launch backends documented separately |
| `wheeltec_rviz2/package.xml` | Declare directly imported/build-required dependencies; optional external launch backends documented separately |
| `wheeltec_slam_toolbox/package.xml` | Declare directly imported/build-required dependencies; optional external launch backends documented separately |
| `wheeltec_ultrasonic/package.xml` | Declare directly imported/build-required dependencies; optional external launch backends documented separately |
| `auto_recharge_ros2/setup.py` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `autoware_wheeltec_interface/setup.py` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `bodyreader_msg/CMakeLists.txt` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `double_lidar_fusion/CMakeLists.txt` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `interfaces/CMakeLists.txt` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `largemodel/setup.py` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `nav2_custom_behaviors/CMakeLists.txt` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `nav2_gps_waypoint_follower/setup.py` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `nav2_waypoint_cycle/setup.py` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `ollama_ros_chat/setup.py` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `ollama_ros_msgs/CMakeLists.txt` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `road_network_planner/CMakeLists.txt` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `simple_follower_ros2/setup.py` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `turn_on_wheeltec_robot/CMakeLists.txt` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `ultralytics_ros2/setup.py` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `wheeltec_bodymsg/CMakeLists.txt` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `wheeltec_bodyreader/CMakeLists.txt` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `wheeltec_cartographer/CMakeLists.txt` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `wheeltec_dual_rtk_driver/setup.py` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `wheeltec_gps_driver/CMakeLists.txt` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `wheeltec_jetracer/setup.py` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `wheeltec_jetracer_msg/CMakeLists.txt` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `wheeltec_joy/CMakeLists.txt` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `wheeltec_mic_msg/CMakeLists.txt` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `wheeltec_multi/CMakeLists.txt` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `wheeltec_nav2/CMakeLists.txt` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `wheeltec_path_follow/CMakeLists.txt` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `wheeltec_radar/CMakeLists.txt` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `wheeltec_robot_kcf/CMakeLists.txt` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `wheeltec_robot_keyboard/setup.py` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `wheeltec_robot_rrt/CMakeLists.txt` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `wheeltec_robot_rtab/CMakeLists.txt` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `wheeltec_rrt_msg/CMakeLists.txt` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `wheeltec_rviz2/CMakeLists.txt` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `wheeltec_slam_toolbox/CMakeLists.txt` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `wheeltec_ultrasonic/setup.py` | Install all retained launch/config resources in matching share paths and retain package documentation/rights notices |
| `wheeltec_robot_rrt/scripts/box_picker.py` | Isolate optional uninstalled demo: robot_navigator/NavigationResult dependency absent; core exploration and C++ action/BT sources retained |
| `wheeltec_robot_rrt/scripts/nav_to_pose_demo.py` | Isolate optional uninstalled demo: robot_navigator/NavigationResult dependency absent; core exploration and C++ action/BT sources retained |
| `wheeltec_jetracer/wheeltec_jetracer/road_following.py` | Use explicit external asset directory for user-supplied Jetson weights/audio; remove inconsistent workstation path suffix; model/control behavior unchanged |
| `wheeltec_radar/radar_udev.sh` | Translate udev comments and restrict device permissions from world-writable 0777 to owner/group 0660; device IDs and aliases unchanged; script not executed |
| `turn_on_wheeltec_robot/wheeltec_udev.sh` | Translate udev comments and restrict device permissions from world-writable 0777 to owner/group 0660; device IDs and aliases unchanged; script not executed |

The cloud vision example also replaces its embedded API credential with `LUC_SYS_MODEL_API_KEY`. Credential-bearing originals and unredacted security diffs are not distributed. The optional SSH utility and site-specific image are excluded. Model weights/audio and proprietary SDK binaries remain external assets with unresolved redistribution rights.

## Remaining integration limits

- The compatibility bringup retains the original Position message and configuration while selecting existing public chassis/IMU executables. No runtime equivalence is claimed. Model geometry and optional sensor backends must be matched independently.
- Nav2 source lineage includes version-specific backports (including route functionality); standard Humble binary packages may not satisfy every plugin configuration. Use the matched API/version and record results.
- Autoware and X5 TROS adapters require their respective message/runtime ecosystems; do not build them indiscriminately in a generic workstation.
- Inference examples require compatible, independently licensed weights and runtimes. Voice SDKs are not supplied. Runtime Chinese prompts are deliberately retained.
- Charging service support is incomplete in the inspected base driver; no safety-sensitive server or firmware logic was enabled. See the charging guide.
- Absolute site/workspace paths retained in application code are listed in package READMEs. Override supported parameters or configure a local copy before use; the original host layout is not a deployment requirement.

## Suggested validation sequence

Resolve selected-package dependencies in the matching platform environment, build and inspect installed resources, then exercise interfaces with recorded data or isolated simulation. Validate missing-sensor, stale-feedback, cancellation, localization loss and command ownership before controlled tests on the exact robot. Record commit, dependency versions, configuration and results separately for each verification level.
