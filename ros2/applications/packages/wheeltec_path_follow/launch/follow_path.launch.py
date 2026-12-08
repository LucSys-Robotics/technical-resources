import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction,
                            IncludeLaunchDescription, SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition, UnlessCondition
import launch_ros.actions


def generate_launch_description():
    # Recorded-path file location.
    pathfilename = DeclareLaunchArgument('pathfilename',default_value='/home/wheeltec/wheeltec_ros2/src/wheeltec_path_follow/path/wheeltec_path')
    # Whether to repeat path following.
    run_in_loop = DeclareLaunchArgument('run_in_loop',default_value='False')
    # Whether to drive around obstacles while following the path:
    # True: detour around obstacles; the actual trajectory changes.
    # False: stop for obstacles; the source suggests this for complex paths/environments.
    avoid = DeclareLaunchArgument('avoid',default_value='True')

    # Parameters for pure_pursuit, the controller branch that stops for obstacles.
    # lookahead_distance_: distance to the point the vehicle follows, in meters.
    lookahead_distance_ = DeclareLaunchArgument('lookahead_distance_',default_value='0.4')
    # Maximum angular speed.
    w_max = DeclareLaunchArgument('w_max',default_value='2.0')
    # Maximum linear speed.
    v_max = DeclareLaunchArgument('v_max',default_value='0.2')
    # Position tolerance, in meters.
    position_tolerance = DeclareLaunchArgument('position_tolerance',default_value='0.05')
    # Obstacle stopping distance, in meters.
    avoid_distance = DeclareLaunchArgument('avoid_distance',default_value='0.5')

    follow_path = launch_ros.actions.Node(
            package='wheeltec_path_follow',
            executable='follow_path.py',
            name='follow_path',
            output='screen',
            parameters=[{'pathfilename': LaunchConfiguration('pathfilename')},
                    {'run_in_loop': LaunchConfiguration('run_in_loop')},
                    {'avoid': LaunchConfiguration('avoid')},]
    )

    pure_pursuit = launch_ros.actions.Node(
            condition=UnlessCondition(LaunchConfiguration('avoid')),
            package='wheeltec_path_follow',
            executable='pure_pursuit',
            name='pure_pursuit',
            output='screen',
            parameters=[{'lookahead_distance_': LaunchConfiguration('lookahead_distance_')},
                    {'w_max': LaunchConfiguration('w_max')},
                    {'v_max': LaunchConfiguration('v_max')},
                    {'position_tolerance': LaunchConfiguration('position_tolerance')},
                    {'avoid_distance': LaunchConfiguration('avoid_distance')},]
    )
    # Extract the nearest-obstacle distance.
    laser_tracker = launch_ros.actions.Node(
            condition=UnlessCondition(LaunchConfiguration('avoid')),
            package='simple_follower_ros2',
            executable='lasertracker',
            name='lasertracker'
            )

    return LaunchDescription([
        pathfilename,run_in_loop,avoid,lookahead_distance_,w_max,v_max,position_tolerance,avoid_distance,
        follow_path,pure_pursuit,laser_tracker
    ])
