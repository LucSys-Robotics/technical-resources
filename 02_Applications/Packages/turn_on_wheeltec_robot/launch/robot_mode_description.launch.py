import os
import yaml
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
import launch_ros.actions
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, SetEnvironmentVariable, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import LoadComposableNodes
from launch_ros.actions import Node
from launch_ros.descriptions import ComposableNode
from nav2_common.launch import RewrittenYaml
from launch_ros.parameter_descriptions import ParameterFile
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command

def load_yaml(file_path: Path) -> dict:
    'Load the YAML configuration file.'
    with open(file_path, 'r') as f:
        return yaml.safe_load(f)


def spawn_robot_nodes(context, *args, **kwargs):
    'Construct nodes through OpaqueFunction and select robot_state_publisher according to parameters.'
    # 1. Read configuration files.
    param_file = LaunchConfiguration('wheeltec_param_yaml').perform(context)
    robot_model_file = LaunchConfiguration('robot_model_yaml').perform(context)
    cfg = load_yaml(Path(param_file))
    model_cfg = load_yaml(Path(robot_model_file))

    # 2. Obtain the robot-model configuration.
    car_mode = LaunchConfiguration('car_mode').perform(context) or cfg['car_mode']
    print(f'[robot_mode_description] 车型: {car_mode}')

    if car_mode not in model_cfg['robot_model']:
        raise ValueError(f'未知车型 "{car_mode}"，请检查 {param_file} 和 {robot_model_file}')

    model_cfg = model_cfg['robot_model'][car_mode]

    # 3. Read robot_state_publisher startup parameters.
    start_state_publisher = LaunchConfiguration('start_state_publisher').perform(context) == 'true'
    print(f'[robot_mode_description] 启动robot_state_publisher: {start_state_publisher}')

    # 4. Construct the URDF path.


    # 5. Construct the node list.
    actions = []

    # 5.1 Start robot_state_publisher conditionally.
    if start_state_publisher:
        urdf_path = os.path.join(
            get_package_share_directory('wheeltec_robot_urdf'),
            'urdf',
            f'{car_mode}_robot.urdf'
        )
        if os.path.exists(urdf_path):
            actions.append(
                Node(
                    package='robot_state_publisher',
                    executable='robot_state_publisher',
                    name='robot_state_publisher',
                    parameters=[{
                        'robot_description': ParameterValue(
                            Command(['xacro ', urdf_path]),
                            value_type=str
                        )
                    }],
                ),
            )
            actions.append(
                Node(
                    package='joint_state_publisher',
                    executable='joint_state_publisher',
                    name='joint_state_publisher',
                )
            )
        else:
            print(f'[robot_mode_description] URDF文件不存在')

    # 5.2 Publish static transforms.
    # Static-transform mapping: YAML configuration key (also the node name) to child_frame_id.
    static_transforms = {
        'base_to_laser':  'laser',
        'base_to_camera': 'camera_link',
        'base_to_link':   'base_link',
        'base_to_gyro':   'gyro_link',
        'base_to_radar':  'radar',
    }
    parent_frame = 'base_footprint'
    # Generate nodes by iterating over dictionary items.
    for cfg_key, child_frame in static_transforms.items():
        if cfg_key in model_cfg:
            tf_data = model_cfg[cfg_key]
            actions.append(
                Node(
                    package='tf2_ros',
                    executable='static_transform_publisher',
                    name=cfg_key,  # Reuse cfg_key as the node name to avoid duplication.
                    arguments=[
                        '--x', str(tf_data[0]),
                        '--y', str(tf_data[1]),
                        '--z', str(tf_data[2]),
                        '--yaw', str(tf_data[3]),
                        '--pitch', str(tf_data[4]),
                        '--roll', str(tf_data[5]),
                        '--frame-id', parent_frame,
                        '--child-frame-id', child_frame,
                    ],
                )
            )
        else:
            print(f'[robot_mode_description] 警告: {robot_model_file} 中缺少 {cfg_key} 配置，已跳过 {child_frame} 的 TF 发布')
    return actions


# Launch description.
def generate_launch_description():
    'Generate the launch description. Parameters: wheeltec_param_yaml and robot_model_yaml are configuration paths; car_mode optionally overrides YAML; start_state_publisher controls model publication and defaults to true.'
    return LaunchDescription([
        # Parameter declarations.

        # Parameter 1: wheeltec configuration file path.
        DeclareLaunchArgument(
            'wheeltec_param_yaml',
            default_value=os.path.join(
                get_package_share_directory('turn_on_wheeltec_robot'),
                'config', 'wheeltec_param.yaml'
            ),
            description='wheeltec_param.yaml配置文件路径'
        ),

        # Parameter 2: robot-model configuration file path.
        DeclareLaunchArgument(
            'robot_model_yaml',
            default_value=os.path.join(
                get_package_share_directory('turn_on_wheeltec_robot'),
                'config', 'robot_model.yaml'
            ),
            description='robot_model.yaml配置文件路径'
        ),

        # Parameter 3: optional robot-model selection.
        DeclareLaunchArgument(
            'car_mode',
            default_value='',   # An empty string uses the YAML default.
            description='车型选择 (mini_akm, mini_mec, S300等)'
        ),

        # Parameter 4: whether to start robot_state_publisher and joint_state_publisher.
        DeclareLaunchArgument(
            'start_state_publisher',
            default_value='true',
            description='是否启动robot_state_publisher,joint_state_publisher（默认true；与机械臂联用时设为false）'
        ),

        # Construct nodes at launch runtime with OpaqueFunction.
        OpaqueFunction(function=spawn_robot_nodes)
    ])
