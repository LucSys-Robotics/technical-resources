import os
from pathlib import Path
import launch
from launch.actions import SetEnvironmentVariable
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction,
                            IncludeLaunchDescription, SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import PushRosNamespace
import launch_ros.actions
from launch.conditions import IfCondition, UnlessCondition


def generate_launch_description():
  base_dir = get_package_share_directory('turn_on_wheeltec_robot')
  base_launch_dir = os.path.join(base_dir,'launch')
  multi_dir = get_package_share_directory('wheeltec_multi')
  multi_launch_dir = os.path.join(multi_dir,'launch')
  nav2_dir = get_package_share_directory('wheeltec_nav2')
  nav2_bringup_dir = get_package_share_directory('nav2_bringup')
  nav2_launch_dir = os.path.join(nav2_bringup_dir,'launch')
  my_map_dir = os.path.join(nav2_dir, 'map')
  my_param_dir = os.path.join(nav2_dir, 'param','wheeltec_params')

# Parameter settings.

  # Follower target coordinates relative to the leader's origin.
  slave_x = DeclareLaunchArgument('slave_x',default_value='0')  # slave_x: target follower X coordinate; positive is ahead of the leader, in meters.
  slave_y = DeclareLaunchArgument('slave_y',default_value='-0.8')   # slave_y: target follower Y coordinate; positive is left of the leader, in meters.
  # Formation mode: 1 makes the follower orbit when the leader rotates; 2 makes the follower rotate in place to imitate the leader.
  multi_mode = DeclareLaunchArgument('multi_mode',default_value='2')
  # Enable obstacle avoidance: True/False; enabled by default.
  avoidance = DeclareLaunchArgument('avoidance', default_value='True')
  max_vel_x = DeclareLaunchArgument('max_vel_x',default_value='0.8')   # Maximum follower linear-speed magnitude.
  min_vel_x = DeclareLaunchArgument('min_vel_x',default_value='0.05')  # Minimum follower linear-speed magnitude.
  max_vel_theta = DeclareLaunchArgument('max_vel_theta',default_value='0.8')   # Maximum follower angular-speed magnitude.
  min_vel_theta = DeclareLaunchArgument('min_vel_theta',default_value='0.05')  # Minimum follower angular-speed magnitude.
# End of parameter settings.


  map_yaml_file = DeclareLaunchArgument('map_yaml_file', default_value=os.path.join(my_map_dir, 'WHEELTEC.yaml'))
  params_file = DeclareLaunchArgument('params_file', default_value=os.path.join(my_param_dir, 'param_mini_4wd.yaml'))
  avoidance_kv = DeclareLaunchArgument('avoidance_kv', default_value='0.4')  # Linear-speed avoidance correction: a larger value increases obstacle-induced slowing.
  avoidance_kw = DeclareLaunchArgument('avoidance_kw', default_value='0.4')  # Angular-speed avoidance correction: a larger value increases turning away from obstacles.
  safe_distence = DeclareLaunchArgument('safe_distence', default_value='0.4')  # Safe-distance boundary in the source configuration; not a certified safety distance.
  danger_distence = DeclareLaunchArgument('danger_distence', default_value='0.2')   # Danger-distance boundary in the source configuration.
  k_v = DeclareLaunchArgument('k_v', default_value='1.0')     # For longitudinal error correction, a larger k_v gives a higher linear velocity.
  k_l = DeclareLaunchArgument('k_l', default_value='1.0')          # For lateral error correction, a larger k_l gives a higher angular velocity.
  k_a = DeclareLaunchArgument('k_a', default_value='1.0')        # For heading-error correction, a larger k_a gives a higher angular velocity.

# Localization settings.
  # Start the base robot nodes.
  wheeltec_robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(base_launch_dir,"turn_on_wheeltec_robot.launch.py")))
  # Start the LiDAR.
  wheeltec_lidar = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(base_launch_dir, 'wheeltec_lidar.launch.py')))
  # Start adaptive Monte Carlo localization (AMCL) for navigation.
  localization = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2_launch_dir,'localization_launch.py')),
            launch_arguments={'map': LaunchConfiguration('map_yaml_file'),
                              'use_sim_time': 'False',
                              'autostart': 'True',
                              'params_file': LaunchConfiguration('params_file'),
                              'use_composition': 'False',
                              'use_respawn': 'False',
                              'container_name': 'nav2_container'}.items())
  # Initialize the follower pose for multi-robot formation.
  set_pose = launch_ros.actions.Node(
            package='wheeltec_multi',
            executable='set_pose.py',
            name='set_pose',
            parameters=[{'slave_x': LaunchConfiguration('slave_x'),
                'slave_y': LaunchConfiguration('slave_y')
            }],
            output='screen')
# End of localization settings.

# Extract the nearest-obstacle distance.
  laser_tracker = launch_ros.actions.Node(
            condition=IfCondition(LaunchConfiguration('avoidance')),
            package='simple_follower_ros2',
            executable='lasertracker',
            name='lasertracker'
            )
# Robot obstacle avoidance.
  multi_avoidance = launch_ros.actions.Node(
            condition=IfCondition(LaunchConfiguration('avoidance')),
            package='wheeltec_multi',
            executable='multi_avoidance',
            name='multi_avoidance',
            parameters=[{'max_vel_x': LaunchConfiguration('max_vel_x'),   # Maximum follower linear-speed magnitude.
                'min_vel_x': LaunchConfiguration('min_vel_x'),            # Minimum follower linear-speed magnitude.
                'max_vel_theta': LaunchConfiguration('max_vel_theta'),    # Maximum follower angular-speed magnitude.
                'min_vel_theta': LaunchConfiguration('min_vel_theta'),    # Minimum follower angular-speed magnitude.
                'avoidance_kv': LaunchConfiguration('avoidance_kv'),     # Linear-speed avoidance correction: a larger value increases obstacle-induced slowing.
                'avoidance_kw': LaunchConfiguration('avoidance_kw'),     # Angular-speed avoidance correction: a larger value increases turning away from obstacles.
                'safe_distence': LaunchConfiguration('safe_distence'),   # Safe-distance boundary in the source configuration; not a certified safety distance.
                'danger_distence': LaunchConfiguration('danger_distence'),  # Danger-distance boundary in the source configuration.
            }],
            output='screen'
            )
# Receive the leader's position and velocity on the follower.
  listen_tfodom = launch_ros.actions.Node(
            package='wheeltec_multi',
            executable='listen_tfodom.py',
            name='listen_tfodom',
            output='screen')
# Follower pose-listener and velocity-controller nodes.
  slave_tf_listener_avoid = launch_ros.actions.Node(
            condition=IfCondition(LaunchConfiguration('avoidance')),
            package='wheeltec_multi',
            executable='multi_slave',
            name='multi_slave',
            parameters=[{'max_vel_x': LaunchConfiguration('max_vel_x'),
                'min_vel_x': LaunchConfiguration('min_vel_x'),
                'max_vel_theta': LaunchConfiguration('max_vel_theta'),
                'min_vel_theta': LaunchConfiguration('min_vel_theta'),
                'multi_mode': LaunchConfiguration('multi_mode'),    # Formation-mode selection.
                'slave_x': LaunchConfiguration('slave_x'),
                'slave_y': LaunchConfiguration('slave_y'),
                'avoidance': LaunchConfiguration('avoidance'),
                'k_v': LaunchConfiguration('k_v'),                  # For longitudinal error correction, a larger k_v gives a higher linear velocity.
                'k_l': LaunchConfiguration('k_l'),                  # For lateral error correction, a larger k_l gives a higher angular velocity.
                'k_a': LaunchConfiguration('k_a'),                  # For heading-error correction, a larger k_a gives a higher angular velocity.
            }],
            output='screen'
            )
# Follower pose-listener and velocity-controller nodes.
  slave_tf_listener = launch_ros.actions.Node(
            condition=UnlessCondition(LaunchConfiguration('avoidance')),
            package='wheeltec_multi',
            executable='multi_slave',
            name='multi_slave',
            parameters=[{'max_vel_x': LaunchConfiguration('max_vel_x'),
                'min_vel_x': LaunchConfiguration('min_vel_x'),
                'max_vel_theta': LaunchConfiguration('max_vel_theta'),
                'min_vel_theta': LaunchConfiguration('min_vel_theta'),
                'multi_mode': LaunchConfiguration('multi_mode'),
                'slave_x': LaunchConfiguration('slave_x'),
                'slave_y': LaunchConfiguration('slave_y'),
                'avoidance': LaunchConfiguration('avoidance'),
                'k_v': LaunchConfiguration('k_v'),
                'k_l': LaunchConfiguration('k_l'),
                'k_a': LaunchConfiguration('k_a'),
            }],
            output='screen',
            remappings=[('/cmd_vel_ori', '/cmd_vel'),]   # Without avoidance, send cmd_vel directly to the follower, bypassing multi_avoidance.
            )

  ld = LaunchDescription()
  # Load parameters.
  ld.add_action(slave_x)
  ld.add_action(slave_y)
  ld.add_action(multi_mode)
  ld.add_action(avoidance)
  ld.add_action(max_vel_x)
  ld.add_action(min_vel_x)
  ld.add_action(max_vel_theta)
  ld.add_action(min_vel_theta)
  ld.add_action(map_yaml_file)
  ld.add_action(params_file)
  ld.add_action(avoidance_kv)
  ld.add_action(avoidance_kw)
  ld.add_action(safe_distence)
  ld.add_action(danger_distence)
  ld.add_action(k_v)
  ld.add_action(k_l)
  ld.add_action(k_a)
  # Load nodes.
  ld.add_action(wheeltec_robot)
  ld.add_action(wheeltec_lidar)
  ld.add_action(localization)
  ld.add_action(set_pose)
  ld.add_action(laser_tracker)
  ld.add_action(multi_avoidance)
  ld.add_action(listen_tfodom)
  ld.add_action(slave_tf_listener)
  ld.add_action(slave_tf_listener_avoid)

  return ld
