from math import radians
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_real_pregrasp(context):
    calibration = LaunchConfiguration('real_calibration').perform(context)
    if not calibration:
        hardware = Path(get_package_share_directory('gimbal_mani_sts3215_hardware'))
        calibration = str(hardware / 'config' / 'sts3215_arm.yaml')
    return [Node(
        package='gimbal_mani_sim',
        executable='real_pregrasp',
        output='screen',
        parameters=[{
            'calibration': calibration,
            'rotation_seconds': ParameterValue(LaunchConfiguration('real_rotation_seconds'), value_type=float),
            'pregrasp_seconds': ParameterValue(LaunchConfiguration('real_pregrasp_seconds'), value_type=float),
            'stage_timeout_seconds': ParameterValue(LaunchConfiguration('real_stage_timeout_seconds'), value_type=float),
        }],
    )]


def generate_launch_description():
    sim = Path(get_package_share_directory('gimbal_mani_sim')) / 'launch'
    control = Path(get_package_share_directory('gimbal_mani_control')) / 'launch'
    gui = LaunchConfiguration('gui')
    port = LaunchConfiguration('port')
    base_yaw = LaunchConfiguration('base_yaw_offset_deg')
    base_x = LaunchConfiguration('base_x_offset')
    base_y = LaunchConfiguration('base_y_offset')
    real_demo = LaunchConfiguration('real_demo')

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('port', default_value='8767'),
        DeclareLaunchArgument('real_demo', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('real_calibration', default_value=''),
        DeclareLaunchArgument('real_rotation_seconds', default_value='1.5'),
        DeclareLaunchArgument('real_pregrasp_seconds', default_value='2.0'),
        DeclareLaunchArgument('real_stage_timeout_seconds', default_value='8.0'),
        DeclareLaunchArgument('base_yaw_offset_deg', default_value='45.0'),
        DeclareLaunchArgument(
            'base_x_offset', default_value='0.1',
            description='베이스의 월드 X 이동 거리(m). 양수는 테이블 방향'),
        DeclareLaunchArgument(
            'base_y_offset', default_value='-0.08',
            description='베이스의 월드 Y 이동 거리(m)'),
        DeclareLaunchArgument(
            'shoulder_pitch_home_position', default_value=str(radians(-88.0)),
            description='숄더 피치 HOME 각도(rad). 기본값은 컨트롤러 하한에서 2도 위'),
        DeclareLaunchArgument(
            'elbow_home_position', default_value=str(radians(88.0)),
            description='엘보 HOME 각도(rad). 기본값은 컨트롤러 상한에서 2도 아래'),
        DeclareLaunchArgument(
            'pre_grasp_distance_m', default_value='0.07',
            description='락온 지점 앞에서 손가락 여유를 포함해 멈출 거리(m)'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(sim / 'gm_controller.launch.py')),
            launch_arguments={
                'gui': gui,
                'tracking_preview': 'true',
                'base_yaw_offset_deg': base_yaw,
                'base_x_offset': base_x,
                'base_y_offset': base_y,
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(control / 'gimbal_stack.launch.py')),
            launch_arguments={'demo_controls': 'true'}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(control / 'arm_stack.launch.py')),
            launch_arguments={
                'demo_controls': 'true',
                'shared_pre_grasp': real_demo,
                'shoulder_pitch_home_position': LaunchConfiguration('shoulder_pitch_home_position'),
                'elbow_home_position': LaunchConfiguration('elbow_home_position'),
                'end_effector_frame': 'gripper_contact_grasp_frame',
                'wrist_to_grasp_local_z_m': '0.0',
                'pre_grasp_distance_m': LaunchConfiguration('pre_grasp_distance_m'),
            }.items(),
        ),
        OpaqueFunction(function=launch_real_pregrasp, condition=IfCondition(real_demo)),
        Node(
            package='gimbal_mani_sim',
            executable='gazebo_camera_view',
            output='screen',
            parameters=[{
                'demo_controls': True,
                'shared_pre_grasp': ParameterValue(real_demo, value_type=bool),
                'port': ParameterValue(port, value_type=int),
                'gimbal_topic': '/gimbal/camera/tracking_debug',
            }],
        ),
    ])
