# wheeltec_jetracer

Jetson visual road-following and laser/detection integration examples.

## Scope and status

ROS 2 Humble, Orin/JetPack 6.2 source snapshot 20260903. Package version: `0.0.0`. LucSys model mapping: **Unknown** unless the shared compatibility matrix explicitly confirms it.

`SOURCE_AVAILABLE`, `DOCUMENTED`. Static preparation checks are recorded in the shared validation summary. `BUILD_VERIFIED`, `RUNTIME_VERIFIED`, `HARDWARE_VERIFIED`: **not established**. Factory preinstallation: **Unknown**.

Requires compatible torch/torchvision/torch2trt, camera and user-supplied trained weights. Original weight/audio files are withheld because separate distribution rights are unconfirmed. Reference source is complete; inference is not ready without those external assets.

## Dependencies and installation

Shared setup: [Quick Start](../../Guides/Quick_Start.md). Select packages for your platform; do not build all platform-specific examples indiscriminately.

Repository-provided dependencies: `turn_on_wheeltec_robot`, `wheeltec_jetracer_msg`.

Declared/build/launch dependencies outside this selection: `ament_copyright`, `ament_flake8`, `ament_index_python`, `ament_pep257`, `cv_bridge`, `geometry_msgs`, `launch`, `launch_ros`, `python3-numpy`, `python3-opencv`, `python3-pil`, `python3-pytest`, `python3-serial`, `sensor_msgs`, `vision_msgs`. Launch dependencies include optional sensor/platform branches; choose the branch before installing. Resolve official ROS packages through the matching ROS distribution, and obtain board SDKs from their rights holders.

Additional imported Python modules: `PIL`, `ament_index_python`, `cv2`, `cv_bridge`, `geometry_msgs`, `launch`, `launch_ros`, `numpy`, `rclpy`, `sensor_msgs`, `serial`, `torch`, `torch2trt`, `torchvision`, `vision_msgs`. Not all Python names are ROS package or pip distribution names; `cv2` is OpenCV, `yaml` is PyYAML, `PIL` is Pillow and `serial` is pyserial. Do not install similarly named unverified packages.

After provisioning the dependencies in a reviewed ROS 2 workspace:

```bash
colcon build --symlink-install --packages-up-to wheeltec_jetracer
source install/setup.bash
```

This is an installation recipe, not a claim that a ROS build was performed locally.

## Entry points

- `ros2 run wheeltec_jetracer road_following` — `wheeltec_jetracer.road_following:main`
- `ros2 run wheeltec_jetracer laser_detect` — `wheeltec_jetracer.laser_detect:main`
- [launch/wheeltec_jetracer.launch.py](launch/wheeltec_jetracer.launch.py) — `ros2 launch wheeltec_jetracer wheeltec_jetracer.launch.py`; inspect its arguments and prerequisites first.

These commands can start motion, sensors or network clients. First inspect launch choices, command ownership and frames; use controlled testing with the actual robot configuration.

## Interfaces and configuration

The following table traces endpoint construction to the retained source. Expressions are literal source expressions, including dynamically configured names; it is not a runtime-discovered topic list.

| Source | Endpoint construction |
|---|---|
| [wheeltec_jetracer/laser_detect.py:13](wheeltec_jetracer/laser_detect.py#L13) | `create_subscription: LaserScan, '/scan', self.register_scan` |
| [wheeltec_jetracer/laser_detect.py:19](wheeltec_jetracer/laser_detect.py#L19) | `create_publisher: LaserPosition, '/laser_distance', 3` |
| [wheeltec_jetracer/road_following.py:107](wheeltec_jetracer/road_following.py#L107) | `create_publisher: Twist, '/cmd_vel', 5` |
| [wheeltec_jetracer/road_following.py:108](wheeltec_jetracer/road_following.py#L108) | `create_publisher: Image, '/image_raw', 10` |
| [wheeltec_jetracer/road_following.py:117](wheeltec_jetracer/road_following.py#L117) | `create_subscription: Detection2DArray, self.detection_topic, self.detection_callback` |
| [wheeltec_jetracer/road_following.py:124](wheeltec_jetracer/road_following.py#L124) | `create_subscription: LaserPosition, '/laser_distance', self.laser_detect_callback` |

Configuration files: [param/v550_akm.yaml](param/v550_akm.yaml), [param/v550_mec.yaml](param/v550_mec.yaml).

Remaining original absolute-path references (review/override or edit a local configuration before use): `wheeltec_jetracer/road_following.py:191`, `wheeltec_jetracer/road_following.py:194`, `wheeltec_jetracer/road_following.py:195`, `wheeltec_jetracer/road_following.py:236`, `wheeltec_jetracer/road_following.py:283`, `wheeltec_jetracer/road_following.py:301`, `wheeltec_jetracer/road_following.py:306`, `wheeltec_jetracer/road_following.py:325`, `wheeltec_jetracer/road_following.py:348`, `wheeltec_jetracer/road_following.py:368`, `wheeltec_jetracer/road_following.py:582`, `wheeltec_jetracer/road_following.py:591`, `wheeltec_jetracer/road_following.py:598`. Paths are retained where changing them could alter application behavior; no workstation layout is promised.

Sample maps, calibration, frames, gains, battery thresholds and sensor values are source examples. They have not been tuned for another chassis. Runtime prompts and interface string values retain their original language where translation would change behavior.

## Maintenance and usage

Maintained by LucSys Robotics. See [NOTICE.md](NOTICE.md), the [Software Usage policy](../../../SOFTWARE_USE_POLICY.md) and [technical changes](../../Guides/Preparation_Changes.md). Original third-party licenses and attribution remain applicable. Source availability does not establish hardware compatibility, safety or preinstallation.

## Additional integration limits

Set `LUCSYS_JETRACER_ASSET_DIR` to your private asset directory containing `model/road_following_model.pth` and the referenced `audio/*.wav` files. The TensorRT state output also uses that model directory, which must be writable. Use only trusted, compatible model files; the source uses torch.load. Original unapproved weights/audio are not provided. The asset-path override does not change inference or control calculations.
