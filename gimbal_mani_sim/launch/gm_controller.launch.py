import os
import re
from math import isfinite, radians

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def _sanitize_urdf_xml(xml: str) -> str:
    xml = re.sub(r"<\?xml[^>]*\?>", "", xml).strip()
    xml = re.sub(r"<!--.*?-->", "", xml, flags=re.DOTALL)
    xml = " ".join(xml.split())
    return xml


def launch_setup(context):
    pkg_share = get_package_share_directory('gimbal_mani_sim')
    description_share = get_package_share_directory('gimbal_mani_description')
    joint_state_topic = LaunchConfiguration('joint_state_topic')
    gazebo_gui = LaunchConfiguration('gui')
    gazebo_server = LaunchConfiguration('server')
    yaw_deg = float(LaunchConfiguration('base_yaw_offset_deg').perform(context))
    if not isfinite(yaw_deg):
        raise ValueError('베이스 회전값은 유한한 각도여야 합니다.')
    yaw_offset = str(radians(yaw_deg))
    x_offset = float(LaunchConfiguration('base_x_offset').perform(context))
    y_offset = float(LaunchConfiguration('base_y_offset').perform(context))
    if not (isfinite(x_offset) and isfinite(y_offset)):
        raise ValueError('베이스 X·Y 이동 값은 유한한 거리여야 합니다.')

    xacro_path = os.path.join(pkg_share, 'urdf', 'gimbal_mani_sim.urdf.xacro')
    world_path = os.path.join(pkg_share, 'worlds', 'gimbal.sdf')

    mesh_prefix = 'file://' + description_share
    doc = xacro.process_file(
        xacro_path,
        mappings={
            'mesh_prefix': mesh_prefix,
            'base_yaw_offset': yaw_offset,
            'base_x_offset': str(x_offset),
            'base_y_offset': str(y_offset),
        })
    robot_desc = doc.toxml()
    robot_desc = _sanitize_urdf_xml(robot_desc)

    # 로봇 관절 상태를 TF로 발행한다.
    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_desc,
            'use_sim_time': True
        }],
        remappings=[('/joint_states', joint_state_topic)],
    )

    # Gazebo 실행
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('gazebo_ros'),
                'launch',
                'gazebo.launch.py'
            )
        ),
        launch_arguments={'world': world_path,
                          'gui': gazebo_gui,
                          'server': gazebo_server,
                          'verbose': 'true'
                          }.items(),
    )

    # Gazebo에 로봇 모델을 생성한다.
    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'gimbal_mani',
        ],
        output='screen',
    )

    # ros2_control 컨트롤러를 순서대로 시작한다.
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '60'
        ],
        output='screen',
    )

    gimbal_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'gimbal_controller',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '60'
        ],
        output='screen',
    )

    arm_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'arm_controller',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '60'
        ],
        output='screen',
    )

    start_joint_state_broadcaster = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_entity,
            on_exit=[joint_state_broadcaster_spawner],
        )
    )

    start_gimbal_controller = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[gimbal_controller_spawner],
        )
    )

    start_arm_controller = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[arm_controller_spawner],
        )
    )

    vision = Node(
        package="gimbal_mani_control",
        executable="vision_node",
        name="vision_node",
        output="screen",
        parameters=[
            {"use_sim_time": True},
            {"input_mode": "sim"},
            {"sim_image_topic": "/gimbal/camera/image_raw"},
            {"tracking_preview": ParameterValue(LaunchConfiguration("tracking_preview"), value_type=bool)},
        ],
    )


    return [
        gazebo,
        node_robot_state_publisher,
        spawn_entity,
        start_joint_state_broadcaster,
        start_gimbal_controller,
        start_arm_controller,
        vision,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'joint_state_topic',
            default_value='/joint_states',
            description='robot_state_publisher가 사용할 관절 상태 토픽'),
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Gazebo 그래픽 클라이언트 실행 여부'),
        DeclareLaunchArgument(
            'server',
            default_value='true',
            description='Gazebo 서버 실행 여부'),
        DeclareLaunchArgument(
            'tracking_preview', default_value='false', choices=['true', 'false'],
            description='짐벌 영상에 추적·락온 표시를 추가'),
        DeclareLaunchArgument(
            'base_yaw_offset_deg', default_value='0.0',
            description='기존 베이스 방향에 더하는 월드 yaw 각도(도)'),
        DeclareLaunchArgument(
            'base_x_offset', default_value='0.0',
            description='베이스의 월드 X 이동 거리(m)'),
        DeclareLaunchArgument(
            'base_y_offset', default_value='0.0',
            description='베이스의 월드 Y 이동 거리(m)'),
        OpaqueFunction(function=launch_setup),
    ])
