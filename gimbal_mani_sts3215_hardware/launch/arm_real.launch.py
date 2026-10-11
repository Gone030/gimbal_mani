import os
import math
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, OpaqueFunction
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


def hold_joint_limits(config):
    minimums, maximums = [], []
    for name in ARM_JOINTS:
        c = config['joints'][name]
        low, high, home = (c[k] for k in ('min_tick', 'max_tick', 'home_tick'))
        if any(type(v) is not int or not 0 <= v <= 4095 for v in (low, high, home)):
            raise ValueError(f'{name}: 정지 목표 tick 범위 오류')
        if c['direction'] not in (-1, 1) or not math.isfinite(c['ros_home']):
            raise ValueError(f'{name}: 정지 목표 방향 또는 HOME 오류')
        if low > high:
            high += 4096
            if home < low:
                home += 4096
        if not low <= home <= high:
            raise ValueError(f'{name}: HOME이 명령 범위 밖임')
        # 역변환 부동소수 오차로 상한을 넘지 않도록 1틱보다 훨씬 작은 여유를 둔다.
        margin = min(1e-6, (high - low) / 4.0)
        endpoints = [c['ros_home'] + c['direction'] * (v - home) * 2 * math.pi / 4096
                     for v in (low + margin, high - margin)]
        minimums.append(min(endpoints))
        maximums.append(max(endpoints))
    return {'hold_min_positions': minimums, 'hold_max_positions': maximums}


def launch_gateway(context, servo_config):
    with open(servo_config.perform(context), encoding='utf-8') as stream:
        limits = hold_joint_limits(yaml.safe_load(stream))
    return [Node(
        package='gimbal_mani_sts3215_hardware',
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
            **limits,
        }],
    )]


def generate_launch_description():
    package_share = get_package_share_directory('gimbal_mani_sts3215_hardware')
    xacro_path = os.path.join(package_share, 'urdf', 'gimbal_mani_sts3215.urdf.xacro')
    controller_config = os.path.join(package_share, 'config', 'controllers_real.yaml')
    default_servo_config = os.path.join(package_share, 'config', 'sts3215_arm.yaml')
    servo_config = LaunchConfiguration('sts3215_config')

    # 런치 인자로 지정한 보정 파일을 xacro 실행 시점에 적용한다.
    robot_description = {
        'robot_description': ParameterValue(
            Command([
                'xacro ', xacro_path,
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

    # 하드웨어와 동일한 런치 인자 보정 파일에서 정지 제한도 읽는다.
    gateway = OpaqueFunction(function=launch_gateway, args=[servo_config])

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
