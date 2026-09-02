import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


ARM_JOINTS = [
    'Shoulder_Rotation',
    'Shoulder_Pitch',
    'Elbow',
    'Wrist_Pitch',
    'Wrist_Roll',
    'Gripper',
]


def generate_launch_description():
    package_share = get_package_share_directory('gimbal_mani_sim')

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
        parameters=[{
            'use_sim_time': True,
            'joint_state_topic': '/real/joint_states',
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

    return LaunchDescription([
        simulation,
        arm_upper,
        command_router,
        state_overlay,
    ])
