# simple_follower_ros2

LiDAR, visual/color, ArUco, line and radar target trackers/followers, including HSV adjustment.

## Scope and status

ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903. Package version: `0.0.0`. LucSys model mapping: **Unknown** unless the shared compatibility matrix explicitly confirms it.

`SOURCE_AVAILABLE`, `DOCUMENTED`. Static preparation checks are recorded in the shared validation summary. `BUILD_VERIFIED`, `RUNTIME_VERIFIED`, `HARDWARE_VERIFIED`: **not established**. Factory preinstallation: **Unknown**.

Select one sensor-specific branch. Position messages are provided by turn_on_wheeltec_robot. ArUco/radar/camera drivers are external. A detected target is not proof of persistent person identity.

## Dependencies and installation

Shared setup: [Quick Start](../../Guides/Quick_Start.md). Select packages for your platform; do not build all platform-specific examples indiscriminately.

Repository-provided dependencies: `turn_on_wheeltec_robot`, `wheeltec_radar`.

Declared/build/launch dependencies outside this selection: `ament_copyright`, `ament_flake8`, `ament_index_python`, `ament_pep257`, `aruco_ros`, `cv_bridge`, `example_interfaces`, `geometry_msgs`, `launch`, `launch_ros`, `message_filters`, `python3-matplotlib`, `python3-numpy`, `python3-opencv`, `python3-pytest`, `radar_msgs`, `sensor_msgs`, `std_msgs`, `usb_cam`, `visualization_msgs`. Launch dependencies include optional sensor/platform branches; choose the branch before installing. Resolve official ROS packages through the matching ROS distribution, and obtain board SDKs from their rights holders.

Additional imported Python modules: `ament_index_python`, `cv2`, `cv_bridge`, `example_interfaces`, `geometry_msgs`, `launch`, `launch_ros`, `matplotlib`, `message_filters`, `numpy`, `radar_msgs`, `rclpy`, `sensor_msgs`, `std_msgs`, `visualization_msgs`. Not all Python names are ROS package or pip distribution names; `cv2` is OpenCV, `yaml` is PyYAML, `PIL` is Pillow and `serial` is pyserial. Do not install similarly named unverified packages.

After provisioning the dependencies in a reviewed ROS 2 workspace:

```bash
colcon build --symlink-install --packages-up-to simple_follower_ros2
source install/setup.bash
```

This is an installation recipe, not a claim that a ROS build was performed locally.

## Entry points

- `ros2 run simple_follower_ros2 line_follow` — `simple_follower_ros2.line_follow:main`
- `ros2 run simple_follower_ros2 laserfollower` — `simple_follower_ros2.laserfollower:main`
- `ros2 run simple_follower_ros2 visualtracker` — `simple_follower_ros2.visualTracker:main`
- `ros2 run simple_follower_ros2 visualfollow` — `simple_follower_ros2.visualFollower:main`
- `ros2 run simple_follower_ros2 adjust_hsv` — `simple_follower_ros2.adjust_hsv:main`
- `ros2 run simple_follower_ros2 lasertracker` — `simple_follower_ros2.laserTracker:main`
- `ros2 run simple_follower_ros2 arfollower` — `simple_follower_ros2.ar_follow:main`
- `ros2 run simple_follower_ros2 radarfollower` — `simple_follower_ros2.radarfollower:main`
- `ros2 run simple_follower_ros2 radarkeyboard` — `simple_follower_ros2.radarkeyboard:main`
- `ros2 run simple_follower_ros2 radarTracker` — `simple_follower_ros2.radarTracker:main`
- `ros2 run simple_follower_ros2 line_follow_model` — `simple_follower_ros2.line_follow_model:main`
- [launch/visual_follower.launch.py](launch/visual_follower.launch.py) — `ros2 launch simple_follower_ros2 visual_follower.launch.py`; inspect its arguments and prerequisites first.
- [launch/line_follower.launch.py](launch/line_follower.launch.py) — `ros2 launch simple_follower_ros2 line_follower.launch.py`; inspect its arguments and prerequisites first.
- [launch/laser_follower.launch.py](launch/laser_follower.launch.py) — `ros2 launch simple_follower_ros2 laser_follower.launch.py`; inspect its arguments and prerequisites first.
- [launch/radar_follower.launch.py](launch/radar_follower.launch.py) — `ros2 launch simple_follower_ros2 radar_follower.launch.py`; inspect its arguments and prerequisites first.
- [launch/aruco_follower.launch.py](launch/aruco_follower.launch.py) — `ros2 launch simple_follower_ros2 aruco_follower.launch.py`; inspect its arguments and prerequisites first.
- [launch/radar_tracker.launch.py](launch/radar_tracker.launch.py) — `ros2 launch simple_follower_ros2 radar_tracker.launch.py`; inspect its arguments and prerequisites first.
- [launch/adjust_hsv.launch.py](launch/adjust_hsv.launch.py) — `ros2 launch simple_follower_ros2 adjust_hsv.launch.py`; inspect its arguments and prerequisites first.

These commands can start motion, sensors or network clients. First inspect launch choices, command ownership and frames; use controlled testing with the actual robot configuration.

## Interfaces and configuration

The following table traces endpoint construction to the retained source. Expressions are literal source expressions, including dynamically configured names; it is not a runtime-discovered topic list.

| Source | Endpoint construction |
|---|---|
| [simple_follower_ros2/visualFollower.py:36](simple_follower_ros2/visualFollower.py#L36) | `create_publisher: Twist, '/cmd_vel', qos` |
| [simple_follower_ros2/visualFollower.py:41](simple_follower_ros2/visualFollower.py#L41) | `create_subscription: PositionMsg, '/object_tracker/current_position', self.positionUpdateCallback` |
| [simple_follower_ros2/visualFollower.py:42](simple_follower_ros2/visualFollower.py#L42) | `create_subscription: StringMsg, '/object_tracker/info', self.trackerInfoCallback` |
| [simple_follower_ros2/visualTracker.py:52](simple_follower_ros2/visualTracker.py#L52) | `create_publisher: PositionMsg, '/object_tracker/current_position', qos` |
| [simple_follower_ros2/radarTracker.py:36](simple_follower_ros2/radarTracker.py#L36) | `create_publisher: PositionMsg, 'object_tracker/current_position', 10` |
| [simple_follower_ros2/radarTracker.py:37](simple_follower_ros2/radarTracker.py#L37) | `create_publisher: StringMsg, 'object_tracker/info', 10` |
| [simple_follower_ros2/radarTracker.py:38](simple_follower_ros2/radarTracker.py#L38) | `create_subscription: RadarScan, '/radarscan', self.registerScan` |
| [simple_follower_ros2/laserfollower.py:54](simple_follower_ros2/laserfollower.py#L54) | `create_publisher: Int8, '/laser_follow_flag', qos` |
| [simple_follower_ros2/laserfollower.py:55](simple_follower_ros2/laserfollower.py#L55) | `create_publisher: Twist, 'cmd_vel', qos` |
| [simple_follower_ros2/laserfollower.py:56](simple_follower_ros2/laserfollower.py#L56) | `create_subscription: PositionMsg, '/object_tracker/current_position', self.positionUpdateCallback` |
| [simple_follower_ros2/laserfollower.py:61](simple_follower_ros2/laserfollower.py#L61) | `create_subscription: StringMsg, '/object_tracker/info', self.trackerInfoCallback` |
| [simple_follower_ros2/radarkeyboard.py:107](simple_follower_ros2/radarkeyboard.py#L107) | `create_publisher: Twist, 'cmd_vel', qos` |
| [simple_follower_ros2/radarkeyboard.py:108](simple_follower_ros2/radarkeyboard.py#L108) | `create_subscription: PositionMsg, 'object_tracker/current_position', registerScan` |
| [simple_follower_ros2/adjust_hsv.py:27](simple_follower_ros2/adjust_hsv.py#L27) | `create_subscription: Image, '/camera/color/image_raw', self.image_callback` |
| [simple_follower_ros2/ar_follow.py:38](simple_follower_ros2/ar_follow.py#L38) | `create_publisher: Twist, '/cmd_vel', qos` |
| [simple_follower_ros2/ar_follow.py:39](simple_follower_ros2/ar_follow.py#L39) | `create_subscription: Marker, '/aruco_single/marker', self.set_cmd_vel` |
| [simple_follower_ros2/line_follow_model.py:40](simple_follower_ros2/line_follow_model.py#L40) | `create_subscription: Image, self.image_input, self.image_callback` |
| [simple_follower_ros2/line_follow_model.py:48](simple_follower_ros2/line_follow_model.py#L48) | `create_publisher: Twist, 'cmd_vel', qos` |
| [simple_follower_ros2/laserTracker.py:33](simple_follower_ros2/laserTracker.py#L33) | `create_publisher: PositionMsg, 'object_tracker/current_position', 10` |
| [simple_follower_ros2/laserTracker.py:34](simple_follower_ros2/laserTracker.py#L34) | `create_publisher: StringMsg, 'object_tracker/info', 10` |
| [simple_follower_ros2/laserTracker.py:35](simple_follower_ros2/laserTracker.py#L35) | `create_subscription: LaserScan, '/scan', self.registerScan` |
| [simple_follower_ros2/radarfollower.py:53](simple_follower_ros2/radarfollower.py#L53) | `create_publisher: Int8, '/radar_follow_flag', qos` |
| [simple_follower_ros2/radarfollower.py:54](simple_follower_ros2/radarfollower.py#L54) | `create_publisher: Twist, 'cmd_vel', qos` |
| [simple_follower_ros2/radarfollower.py:55](simple_follower_ros2/radarfollower.py#L55) | `create_subscription: PositionMsg, '/object_tracker/current_position', self.positionUpdateCallback` |
| [simple_follower_ros2/radarfollower.py:60](simple_follower_ros2/radarfollower.py#L60) | `create_subscription: StringMsg, '/object_tracker/info', self.trackerInfoCallback` |
| [simple_follower_ros2/line_follow.py:35](simple_follower_ros2/line_follow.py#L35) | `create_subscription: Image, self.image_input, self.image_callback` |
| [simple_follower_ros2/line_follow.py:41](simple_follower_ros2/line_follow.py#L41) | `create_publisher: Twist, 'cmd_vel', qos` |

Interface definition: [msg/Position.msg](msg/Position.msg).

Configuration files: [param/PID_visual_param.yaml](param/PID_visual_param.yaml), [param/pid_laser_param.yaml](param/pid_laser_param.yaml), [parameters/ar_param.yaml](parameters/ar_param.yaml), [parameters/PID_visual_param.yaml](parameters/PID_visual_param.yaml), [parameters/PID_laser_param.yaml](parameters/PID_laser_param.yaml).

Sample maps, calibration, frames, gains, battery thresholds and sensor values are source examples. They have not been tuned for another chassis. Runtime prompts and interface string values retain their original language where translation would change behavior.

## Maintenance and usage

Maintained by LucSys Robotics. See [NOTICE.md](NOTICE.md), the [Software Usage policy](../../../SOFTWARE_USE_POLICY.md) and [technical changes](../../Guides/Preparation_Changes.md). Original third-party licenses and attribution remain applicable. Source availability does not establish hardware compatibility, safety or preinstallation.
