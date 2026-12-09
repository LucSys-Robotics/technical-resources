# Application integration Quick Start

Scope: a correctly matched ROS 2 Humble environment, controller and sensors. These instructions are preparation guidance, not a hardware validation record. Start with the [matrix](../../03_Shared_Resources/Compatibility_and_Support/Compatibility_Matrix.md); obtain source through the [existing model/download pages](../../01_Products/README.md).

## Establish the base

1. Build and connect the three packages in the [public chassis driver guide](../../03_Shared_Resources/ROS2_Drivers/chassis-drivers/humble-20260903/README.md). Confirm the correct firmware/protocol and actual serial device.
2. Check odometry, IMU and voltage feedback with motors safely restrained. Keep a physical stop available. A zero velocity message does not isolate power.
3. Install only the model geometry and [sensor drivers](../../03_Shared_Resources/Manuals/sensors/README.md) matching the physical configuration. Confirm measured TF and topic timestamps. Do not use geometry selection as a firmware selector.
4. Choose one application from the [coverage table](../README.md). Check its source availability and license before attempting installation. The catalog now links directly to the supplied application/support packages; external dependencies are listed per package.

## Select one command owner

Navigation, following, teleoperation, path tracking and docking can all produce motion commands. Do not start multiple controllers of the same chassis simultaneously. Check publishers before enabling an application:

```bash
ros2 topic info /cmd_vel --verbose
ros2 topic list -t
ros2 node list
```

These commands inspect ROS state and do not prove a motor safety function. Application launch files may start their own `turn_on_wheeltec_robot` chassis and sensors. They cannot be assumed to work by merely renaming that package to `lucsys_chassis_driver`; review topic/frame/configuration contracts first.

## Start with a non-motion application

The [included relocalization package](../Packages/auto_relocalization/README.md) consumes scan/map data and publishes an initial pose. It does not publish velocity. Build it in a separate workspace using its README. Test with an appropriate recorded dataset or restrained robot and an isolated ROS graph before allowing a navigation stack to consume its result. The pose can affect downstream motion even though this node does not command motors.

## Diagnose integration failures

| Failure | Check |
|---|---|
| Package not found | Whether it is actually distributed; correct ROS environment and sourced overlay |
| Build/import failure | Exact dependency manifest, architecture and SDK ABI; do not copy arbitrary binaries |
| Map or config file missing | Actual installed package share path and explicit user file path |
| No scan/odometry | Sensor/driver process, topic type/remap, QoS and timestamps |
| Localization offset | Frame conventions, map origin, measured extrinsics and odometry consistency |
| Unexpected movement | Stop through the physical safety mechanism, then inspect command ownership and configuration |

Record exact package versions, environment and the test performed. Static syntax success is not `BUILD_VERIFIED`; a successful build is not `RUNTIME_VERIFIED` or `HARDWARE_VERIFIED`. Reference application availability does not establish factory preinstallation.

## Build a selected application from this repository

Source a matching ROS 2 Humble installation, place only the selected application packages and their in-repository dependencies under your workspace `src`, and reuse the existing chassis-driver packages where required. Keep X5 TROS and Autoware adapters in their matching platform workspaces. The package README lists entry points and external dependencies; install the matching ROS/upstream dependencies before `colcon build --packages-up-to <package>`. Do not force unresolved rosdep keys to arbitrary substitutes.

The compatibility bringup package preserves `turn_on_wheeltec_robot/msg/Position`. Its base serial/IMU launch entries reuse `lucsys_chassis_driver`; this integration has not been runtime verified. A launch file may still select external camera, LiDAR, proprietary voice or model assets. Start those branches only when the exact dependency exists.

Check `ros2 pkg executables <package>`, `ros2 launch <package> <launch_file> --show-args`, installed configuration paths and the ROS graph before enabling motion. A successful argument listing is not a functional test.

## Obtain and integrate the source

```bash
git clone https://github.com/LucSys-Robotics/technical-resources.git
mkdir -p "$HOME/lucsys_ws/src"
```

Alternatively, use GitHub **Code → Download ZIP** on the repository homepage. Under `02_Applications/Packages/`, select the package and in-repository dependencies identified by its README. Copy or symlink only those directories into your workspace `src`; include the existing chassis-driver packages when required. Keep X5 TROS and Autoware packages in matching environments. Retain license/notice files and the shared applicable license texts when redistributing a subset.

Source the matching ROS installation, install the documented external dependencies, then build the selected dependency closure with `colcon build --symlink-install --packages-up-to PACKAGE_NAME` and source `install/setup.bash`. Replace `PACKAGE_NAME` with the selected package. No build or runtime success is implied by these instructions.
