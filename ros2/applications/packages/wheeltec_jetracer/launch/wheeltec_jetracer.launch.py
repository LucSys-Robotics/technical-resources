#!/usr/bin/env python3
# coding: utf-8

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch.conditions import IfCondition, UnlessCondition

def generate_launch_description():
    # Get the package path.
    wheeltec_jetracer_dir = get_package_share_directory('wheeltec_jetracer')

    # Set environment variables (optional, for display output).
    set_env = SetEnvironmentVariable(
        name='RCUTILS_CONSOLE_OUTPUT_FORMAT',
        value='[{severity}][{time}][{name}]: {message}'
    )

    # Select v550_akm or v550_mec.
    # config_file = LaunchConfiguration('config_file',
    #     default=PathJoinSubstitution([
    #         wheeltec_jetracer_dir, 'params', 'v550_mec.yaml'
    #     ])
    # )
    params_file = os.path.join(
        get_package_share_directory('wheeltec_jetracer'),
        'param',
        'v550_mec.yaml'
    )

    # Create the laser detection node.
    laser_detect_node = Node(
        package='wheeltec_jetracer',
        executable='laser_detect',
        name='laser_detect',
        output='screen'
    )

    # Create the path-following node.
    road_following_node = Node(
        package='wheeltec_jetracer',
        executable='road_following',
        name='wheeltec_jetracer',
        output='screen',
        parameters=[params_file]
    )

    # Include the laser-following node.
    # simple_follower_launch = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource([
    #         PathJoinSubstitution([
    #             get_package_share_directory('simple_follower_ros2'),
    #             'launch',
    # 'laserTracker.launch.py' — ROS 2 launch files normally use the .py extension.
    #         ])
    #     ]),
    #     condition=IfCondition(LaunchConfiguration('launch_simple_follower', default='true'))
    # )

    # Include the base robot nodes.
    turn_on_robot_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                get_package_share_directory('turn_on_wheeltec_robot'),
                'launch',
                'turn_on_wheeltec_robot.launch.py'
            ])
        ]),
        condition=IfCondition(LaunchConfiguration('launch_robot', default='true'))
    )

    # Include the LiDAR launch entry.
    lidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                get_package_share_directory('turn_on_wheeltec_robot'),
                'launch',
                'wheeltec_lidar.launch.py'
            ])
        ]),
        condition=IfCondition(LaunchConfiguration('launch_lidar', default='true'))
    )


    # Create the launch description.
    ld = LaunchDescription()

    # Add environment settings.
    ld.add_action(set_env)

    # Add nodes.
    ld.add_action(laser_detect_node)
    ld.add_action(road_following_node)

    # Add included launch files.
    ld.add_action(turn_on_robot_launch)
    ld.add_action(lidar_launch)

    return ld
