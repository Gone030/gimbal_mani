import os
import math
import xml.etree.ElementTree as ET
import yaml
import xacro

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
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


def common_joint_limits(config, model):
    minimums, maximums = [], []
    real_minimums, real_maximums = [], []
    for name in ARM_JOINTS:
        c = config['joints'][name]
        low, high, home = c['min_tick'], c['max_tick'], c['home_tick']
        if any(type(v) is not int or not 0 <= v <= 4095 for v in (low, high, home)):
            raise ValueError(f'{name}: 잘못된 tick 범위')
        if c['direction'] not in (-1, 1) or not math.isfinite(c['ros_home']):
            raise ValueError(f'{name}: 잘못된 방향 또는 HOME')
        if low > high:
            high += 4096
            if home < low:
                home += 4096
        if not low <= home <= high:
            raise ValueError(f'{name}: HOME이 안전 범위 밖이다')
        endpoints = [c['ros_home'] + c['direction'] * (v - home) * 2 * math.pi / 4096
                     for v in (low, high)]
        real_minimums.append(min(endpoints))
        real_maximums.append(max(endpoints))
        limit = model.find(f"joint[@name='{name}']/limit")
        minimum = max(min(endpoints), float(limit.get('lower')))
        maximum = min(max(endpoints), float(limit.get('upper')))
        if minimum > maximum or not minimum <= c['ros_home'] <= maximum:
            raise ValueError(f'{name}: 모델과 실기체의 공통 HOME/범위가 없다')
        minimums.append(minimum)
        maximums.append(maximum)
    return ({'joint_min_positions': minimums, 'joint_max_positions': maximums},
            {'real_min_positions': real_minimums, 'real_max_positions': real_maximums})


def generate_launch_description():
    package_share = get_package_share_directory('gimbal_mani_sim')
    ui_enabled = LaunchConfiguration('ui')
    # 보정 YAML을 한 곳에서 읽어 상위 IK와 양쪽 명령 라우터에 같은 제한을 전달한다.
    hardware_share = get_package_share_directory('gimbal_mani_sts3215_hardware')
    with open(os.path.join(hardware_share, 'config', 'sts3215_arm.yaml'), encoding='utf-8') as stream:
        config = yaml.safe_load(stream)
    description_share = get_package_share_directory('gimbal_mani_description')
    model = ET.fromstring(xacro.process_file(
        os.path.join(description_share, 'urdf', 'gimbal_mani.urdf.xacro')).toxml())
    limits, real_limits = common_joint_limits(config, model)
    home_recovery_minimums = real_limits['real_min_positions'].copy()
    home_recovery_maximums = real_limits['real_max_positions'].copy()
    for name in ('Shoulder_Pitch', 'Elbow'):
        joint = config['joints'][name]
        index = ARM_JOINTS.index(name)
        for tick in (joint.get('feedback_min_tick', joint['min_tick']),
                     joint.get('feedback_max_tick', joint['max_tick'])):
            angle = joint['ros_home'] + joint['direction'] * (tick - joint['home_tick']) * 2 * math.pi / 4096
            home_recovery_minimums[index] = min(home_recovery_minimums[index], angle)
            home_recovery_maximums[index] = max(home_recovery_maximums[index], angle)

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(package_share, 'launch', 'gm_controller.launch.py')),
        launch_arguments={
            'joint_state_topic': '/joint_states_authoritative',
        }.items(),
    )

    # ARM 제어 계산은 실기체 관절 상태만 측정값으로 사용한다.
    arm_upper = Node(
        package='gimbal_mani_control',
        executable='arm_upper_layer_main',
        name='arm_upper_layer_main',
        output='screen',
        condition=UnlessCondition(ui_enabled),
        parameters=[{
            'use_sim_time': True,
            'joint_state_topic': '/real/joint_states',
            'shoulder_pitch_home_position': float(config['joints']['Shoulder_Pitch']['ros_home']),
            'gripper_home_position': float(config['joints']['Gripper']['ros_home']),
            **limits,
        }],
    )

    # 같은 trajectory를 Gazebo와 Raspberry Pi에 동시에 전달한다.
    command_router = Node(
        package='gimbal_mani_control',
        executable='jt_command_router',
        name='arm_joint_trajectory_router',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'mode': 'mirror',
            'input_topic': '/joint_trajectory_in/arm',
            'simulation_output_topic': '/arm_controller/joint_trajectory',
            'real_output_topic': '/real/arm/trajectory_cmd',
            'heartbeat_topic': '/real/arm/heartbeat',
            'allowed_joints': ARM_JOINTS,
            'heartbeat_hz': 10.0,
            **limits,
        }],
    )

    # Gazebo의 짐벌 상태는 유지하고 ARM 6축만 실기체 값으로 덮어쓴다.
    state_overlay = Node(
        package='gimbal_mani_control',
        executable='joint_state_overlay',
        name='arm_joint_state_overlay',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'base_topic': '/joint_states',
            'override_topic': '/real/joint_states',
            'output_topic': '/joint_states_authoritative',
            'override_joints': ARM_JOINTS,
            'publish_hz': 50.0,
            'override_timeout_sec': 0.5,
        }],
    )

    auto_home = Node(
        package='gimbal_mani_sim',
        executable='mirror_auto_home',
        output='screen',
        condition=IfCondition(LaunchConfiguration('auto_home')),
        parameters=[{'expected_joints': ARM_JOINTS}],
    )

    ui = Node(
        package='gimbal_mani_sim',
        executable='arm_mirror_ui',
        output='screen',
        condition=IfCondition(ui_enabled),
        parameters=[{
            'port': ParameterValue(LaunchConfiguration('ui_port'), value_type=int),
            'calibrated': config['calibrated'],
            'servo_ids': [config['joints'][name]['id'] for name in ARM_JOINTS],
            'home_positions': [float(config['joints'][name]['ros_home']) for name in ARM_JOINTS],
            'rotation_home_tick': config['joints']['Shoulder_Rotation']['home_tick'],
            'rotation_direction': config['joints']['Shoulder_Rotation']['direction'],
            'home_recovery_min_positions': home_recovery_minimums,
            'home_recovery_max_positions': home_recovery_maximums,
            'home_tolerance_ticks': [config['joints'][name].get('position_tolerance_tick', 10)
                                     for name in ARM_JOINTS],
            **limits,
            **real_limits,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'auto_home',
            default_value='false',
            choices=['true', 'false'],
            description='양쪽 ARM 제어가 준비되면 실기체 출력을 활성화하고 HOME을 한 번 요청',
        ),
        DeclareLaunchArgument(
            'ui', default_value='false', choices=['true', 'false'],
            description='ARM 자동 제어 대신 브라우저에서 HOME과 슬라이더 명령을 입력'),
        DeclareLaunchArgument('ui_port', default_value='8765', description='로컬 ARM UI 포트'),
        simulation,
        arm_upper,
        command_router,
        state_overlay,
        GroupAction(actions=[auto_home], condition=UnlessCondition(ui_enabled)),
        ui,
    ])
