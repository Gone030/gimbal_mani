import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


ARM_JOINTS = [
    'Shoulder_Rotation',
    'Shoulder_Pitch',
    'Elbow',
    'Wrist_Pitch',
    'Wrist_Roll',
    'Gripper',
]


def generate_launch_description():
    package_share = get_package_share_directory('gimbal_mani')
    xacro_path = os.path.join(package_share, 'urdf', 'gimbal_mani.urdf.xacro')
    controller_config = os.path.join(package_share, 'config', 'controllers_real.yaml')
    default_servo_config = os.path.join(package_share, 'config', 'sts3215_arm.yaml')
    servo_config = LaunchConfiguration('sts3215_config')

    # 런치 인자로 지정한 보정 파일을 xacro 실행 시점에 적용한다.
    robot_description = {
        'robot_description': ParameterValue(
            Command([
                'xacro ', xacro_path,
                ' hardware_mode:=sts3215',
                ' sts3215_config:=', servo_config,
            ]),
            value_type=str,
        )
    }

    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        namespace='real',
        output='screen',
        parameters=[robot_description, controller_config, {'use_sim_time': False}],
    )

    joint_state_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', '/real/controller_manager',
            '--controller-manager-timeout', '60',
        ],
        output='screen',
    )

    arm_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'arm_controller',
            '--controller-manager', '/real/controller_manager',
            '--controller-manager-timeout', '60',
        ],
        output='screen',
    )

    start_arm_controller = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_spawner,
            on_exit=[arm_controller_spawner],
        )
    )

    gateway = Node(
        package='gimbal_mani',
        executable='real_command_gateway',
        name='real_command_gateway',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'command_input_topic': '/real/arm/trajectory_cmd',
            'controller_output_topic': '/real/arm_controller/joint_trajectory',
            'heartbeat_topic': '/real/arm/heartbeat',
            'joint_state_input_topic': '/real/joint_state_broadcaster/joint_states',
            'joint_state_output_topic': '/real/joint_states',
            'enable_service': '/real/arm/set_enabled',
            'expected_joints': ARM_JOINTS,
            'heartbeat_timeout_sec': 0.5,
            'hold_time_sec': 0.2,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'sts3215_config',
            default_value=default_servo_config,
            description='STS3215 ID와 영점 보정값 파일'),
        control_node,
        joint_state_spawner,
        start_arm_controller,
        gateway,
    ])
