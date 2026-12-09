# Following and visual tracking

The inspected `simple_follower_ros2` package offers different target-following mechanisms. Its source is included; see the package README and Software Usage policy. KCF and bodyreader examples have separate dependencies. The entries below are source-derived integration guidance, not tested vehicle features or evidence of preinstallation.

| Entry in `simple_follower_ros2` | Inputs/dependencies | What it does not establish |
|---|---|---|
| `laser_follower.launch.py` | LiDAR, `lasertracker`, `laserfollower`, chassis bringup | Identity recognition of a particular person |
| `visual_follower.launch.py` | Camera, `visualtracker`, `visualfollow`; Width/Height parameters | Universal camera support or re-identification |
| `aruco_follower.launch.py` | `aruco_ros`, camera calibration, actual marker geometry/ID | Generic person following |
| `line_follower.launch.py` | RGB image; depth-camera or `usb_cam` branch | General obstacle avoidance or navigation |
| `radar_follower.launch.py` | `wheeltec_radar`, `radarTracker`, `radarfollower` | Compatibility with an arbitrary radar |
| `radar_tracker.launch.py` | Radar target observations | Full following control simply from a tracker label |

## Prepare and operate

Use a lawfully obtained matched workspace with all dependent packages, not just the follower directory. Inspect launch files before use: they start chassis bringup and sensors. Validate the target observation first while preventing drive motion, then enable one motion controller in a supervised commissioning area.

For the inspected LiDAR route, the entry is `ros2 launch simple_follower_ros2 laser_follower.launch.py`. For visual following it is `ros2 launch simple_follower_ros2 visual_follower.launch.py`. These commands require the included package and its documented external dependencies; they have not been runtime verified. Follow the package installation instructions and avoid duplicate chassis drivers.

The visual launch defaults to 640 × 480 and contains a camera-specific height note for Dabai/Gemini. Confirm the actual stream dimensions; do not treat those defaults as every camera's settings. The ArUco launch contains a particular marker ID/size and rectification setting; inspect and match the physical marker/calibration before operation. The USB line-following route uses `/image_raw`, while the other route uses `/camera/color/image_raw`.

## Diagnose and validate

For no target, check sensor output, topic remapping, image dimensions/calibration and the correct target type. For unstable tracking, record target observations and timestamps before changing controller parameters. HSV adjustment has its own `adjust_hsv.launch.py`; it is a camera/target configuration workflow, not a universal correction.

Test target loss, reacquisition, occlusion and stop behavior explicitly on the exact configuration. A laser cluster, colored target, marker, KCF track or generic body detection is not proof of following a specific person's identity after occlusion. Do not advertise identity-based re-identification without a separately evidenced implementation and validation.

## Included source entry points

[simple_follower_ros2](../Packages/simple_follower_ros2/README.md), [wheeltec_robot_kcf](../Packages/wheeltec_robot_kcf/README.md). See each package for exact environment, dependencies and unverified deployment conditions.
