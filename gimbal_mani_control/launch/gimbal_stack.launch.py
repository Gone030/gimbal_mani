from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    # 상위 계층에서 짐벌 제어를 계산한다.
    gimbal_upper = Node(
        package="gimbal_mani_control",
        executable="gimbal_upper_layer_main",
        name="gimbal_upper_layer_main",
        output="screen",
        parameters=[{"use_sim_time": True,
                     "demo_controls": ParameterValue(LaunchConfiguration("demo_controls"), value_type=bool)}],
    )

    # 하위 계층에서 짐벌 trajectory를 컨트롤러로 전달한다.
    jt_bridge_gimbal = Node(
        package="gimbal_mani_control",
        executable="jt_command_bridge",
        name="jt_command_bridge_gimbal",
        output="screen",
        parameters=[
            {"use_sim_time": True},
            {"input_joint_trajectory_topic": "/joint_trajectory_in/gimbal"},
            {"output_joint_trajectory_topic": "/gimbal_controller/joint_trajectory"},
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument("demo_controls", default_value="false", choices=["true", "false"]),
        gimbal_upper,
        jt_bridge_gimbal,
    ])
