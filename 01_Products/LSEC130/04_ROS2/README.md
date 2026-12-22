# ROS 2 Integration

Use the existing [auto_recharge_ros2 package](../../../02_Applications/Packages/auto_recharge_ros2/) in the maintained Humble application workspace. Follow the shared [Quick Start](../../../02_Applications/Guides/Quick_Start.md) for platform dependencies. Retain the existing chassis driver, bringup, sensors and model configuration; the 2024 replacement files are not a full replacement workspace.

## Installation and Configuration

From your configured workspace root after sourcing ROS 2 Humble:

```bash
colcon build --symlink-install --packages-up-to auto_recharge_ros2
source install/setup.bash
mkdir -p "$HOME/.ros/lucsys/ros2"
export LUCSYS_CHARGER_CONFIG_FILE="$HOME/.ros/lucsys/ros2/robot_info.yaml"
export LUCSYS_CHARGER_POSITION_FILE="$HOME/.ros/lucsys/ros2/Charger_Position.json"
CHARGER_SHARE="$(ros2 pkg prefix --share auto_recharge_ros2)"
if [ ! -e "$LUCSYS_CHARGER_CONFIG_FILE" ]; then
  cp "$CHARGER_SHARE/robot_info.yaml" "$LUCSYS_CHARGER_CONFIG_FILE"
fi
if [ ! -e "$LUCSYS_CHARGER_POSITION_FILE" ]; then
  cp "$CHARGER_SHARE/Charger_Position.json" "$LUCSYS_CHARGER_POSITION_FILE"
fi
```

For an existing robot, use its calibrated JSON and configuration rather than the sample. Edit `robot_info.car_mode`, `BatteryCapacity`, `diff_point` and `diff_angle` in the selected YAML before starting. Calibrate a new station pose before issuing q. The environment overrides are already supported by the maintained code; legacy default paths remain for existing installations.

## Mapping and Navigation

The following launch files are present in the maintained application packages. They require the matched `turn_on_wheeltec_robot` bringup, lidar and Nav2 dependencies. Source the workspace in every terminal.

```bash
ros2 launch wheeltec_slam_toolbox online_async_launch.py
```

Save from another terminal after mapping:

```bash
ros2 run nav2_map_server map_saver_cli -f "$HOME/lsec130_map"
```

Stop mapping and start navigation:

```bash
ros2 launch wheeltec_nav2 wheeltec_nav2.launch.py map:="$HOME/lsec130_map.yaml"
```

In the interactive terminal with both environment variables set:

```bash
ros2 run auto_recharge_ros2 auto_recharge
```

The map saver executable is referenced by the existing `wheeltec_nav2/save_map.launch.py`; calling it directly avoids that launch file's fixed workspace output paths. The navigation launch declares the `map` argument used above. Start only one owner of the chassis driver and velocity commands.

## Calibration and Interfaces

Use `charger_position_update` to set the station pose and `/goal_marker` (`MarkerArray`) to inspect it. Node: `auto_recharger`. The environment-selected JSON is written when the pose is updated. Both calibration offsets are read from the selected YAML.

`q` starts the return sequence; `e` invokes stop/departure logic. The `t` and `y` paths call `/set_charge`; the inspected base driver does not expose an active server for that service. These service tests are not a validated docking path. See the [shared charging integration guide](../../../02_Applications/Guides/Charging.md).

The low-voltage checks remain 20 V (`Plus`) and 10 V (`Mini`), with filtering. Battery capacity affects the displayed estimate and does not set the low-voltage threshold. No new chassis compatibility or runtime qualification is claimed.
