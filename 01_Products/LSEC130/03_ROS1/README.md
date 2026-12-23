# ROS 1 Integration

Use the maintained [auto_recharge_ros package](../../../02_Applications/ROS1/auto_recharge_ros/). Keep an existing matched ROS 1 chassis workspace with `turn_on_wheeltec_robot`. Do not replace the complete chassis package with isolated replacement files. The verified launch names below come from the Noetic JP515 2025-12-26 workspace; this publication does not validate all ROS 1 distributions.

## Installation

After backing up your existing workspace, copy only `02_Applications/ROS1/auto_recharge_ros` from this repository into that workspace's `src` directory. Do not add a second copy if the package already exists. From the workspace root, after sourcing your ROS 1 distribution:

```bash
rosdep install --from-paths src/auto_recharge_ros --ignore-src -r -y
catkin_make
source devel/setup.bash
mkdir -p "$HOME/.ros/lucsys/ros1"
export LUCSYS_CHARGER_POSITION_FILE="$HOME/.ros/lucsys/ros1/Charger_Position.json"
# Preserve an existing calibration; only create the sample when the file is absent.
if [ ! -e "$LUCSYS_CHARGER_POSITION_FILE" ]; then
  cp "$(rospack find auto_recharge_ros)/scripts/Charger_Position.json" "$LUCSYS_CHARGER_POSITION_FILE"
fi
```

Calibrate the copied sample before requesting a return. For an existing installation, copy your existing calibrated JSON instead. The environment variable can also point directly to that existing file.

Required runtime packages are declared in `package.xml`: rospy, std_msgs, turtlesim, geometry_msgs, actionlib_msgs, visualization_msgs, nav_msgs, move_base_msgs, tf and tf2_ros. The source launch file is installed with the package.

## Mapping and Navigation

The installed chassis workspace must already provide the mapping/navigation launch files and its sensor dependencies. Run commands in separate terminals as needed; source the workspace in each terminal.

```bash
roslaunch turn_on_wheeltec_robot mapping.launch
```

Save from a second terminal:

```bash
rosrun map_server map_saver -f "$HOME/lsec130_map"
```

After stopping mapping, start navigation with the saved map:

```bash
roslaunch turn_on_wheeltec_robot navigation.launch map_file:="$HOME/lsec130_map.yaml"
```

In an interactive terminal with the pose-file environment set:

```bash
roslaunch auto_recharge_ros auto_recharger_node.launch
```

Set `diff_point` and `diff_angle` in the charging launch configuration. Keep the existing `/wheeltec_robot/car_mode` and `/robot_BatteryCapacity` parameter names. The pose update topic is `charger_position_update`, the marker topic is `/path_point`, and normal charging mode-setting requires `/set_charge` (`turtlesim/Spawn`).

## Validation Boundary

These are source-checked commands, not a successful build or robot test. The retry counter and lowercase `p` call are corrected in the [2026-12-23 fix](Service_Retry_Fix.md); 12 mocked controller regression tests pass. A complete matched ROS 1 chassis driver and tested failure handling are prerequisites for operation. The independent ROS 1 and ROS 2 packages are both retained.

## Version selection

The charging script in the Noetic JP515 2025-12-26 workspace is byte-identical to the original input implementation, before the documented LucSys cleanup and 2026-12-23 retry/p-key fix, and its chassis driver advertises `/set_charge`. A separate 2026 Melodic implementation changes `robot_recharge_flag` from `Int8` to `UInt8`, removes the service path and changes voltage filtering and departure timing. It is not a drop-in update for this Noetic interface and is not installed over it.

## Service Attempts and Diagnostic Key

`set_charge_mode(value, max_callcount=10)` keeps its existing signature and `None` return behavior. `max_callcount` is an integer total-attempt limit, including the first call; zero or negative values make no service calls. The service-discovery wait remains 2 seconds. Failed responses and `rospy.ServiceException` consume one attempt; retries are spaced by 0.1 seconds, with no sleep after success or the final failure. ROS shutdown prevents further attempts.

Lowercase `p` re-sends the current `chargeflag` through `/set_charge`; it does not choose a new mode. Existing values 0, 1 and 2 are passed unchanged in request field `x`. Re-sending an active mode may cause the chassis to act on that mode; `p` is not a stop key. The normal low-voltage and periodic processing still runs in the same keyboard iteration.

The attempt limit is not a wall-clock timeout: an individual synchronous ROS service call can still block. Exhausting retries logs the existing communication-failure message and returns; callers still do not receive a success/failure result. No charging-state rollback or new motion guarantee is introduced. Validate failed disable commands and shutdown on the matched chassis before operation.
