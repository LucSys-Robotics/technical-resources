# auto_recharge_ros

Maintained by LucSys Robotics.

ROS 1 charging integration with station calibration, return navigation and chassis charging-mode service calls. See the [LSEC130 ROS 1 setup](../../../01_Products/LSEC130/03_ROS1/README.md) for installation, configuration and the bounded service-attempt behavior.

Package: `auto_recharge_ros`. Executable: `auto_recharger.py`. Node: `auto_recharger`. Launch: `auto_recharger_node.launch`. No chassis driver is included here.

The station pose path is selected with `LUCSYS_CHARGER_POSITION_FILE`, defaulting to `~/.ros/lucsys/ros1/Charger_Position.json`. Initialize a writable file and calibrate it before use. Runtime topics and parameters, including `/wheeltec_robot/car_mode`, are preserved. This release translates comments and terminal messages, adds Python runtime dependencies and install rules, and removes the fixed username from the pose path.

The 2026-12-23 fix bounds failed service attempts and passes the current mode for lowercase `p`. See the [fix notes](../../../01_Products/LSEC130/03_ROS1/Service_Retry_Fix.md). Twelve mocked controller regression tests pass; Python syntax and XML/install references are also checked statically. Catkin compilation, ROS runtime and hardware testing are not established.
