from math import pi

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():

    # 상위 계층에서 ARM 제어를 계산한다.
    arm_upper = Node(
        package="gimbal_mani_control",
        executable="arm_upper_layer_main",
        name="arm_upper_layer_main",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "demo_controls": ParameterValue(LaunchConfiguration("demo_controls"), value_type=bool),
            "shared_pre_grasp": ParameterValue(LaunchConfiguration("shared_pre_grasp"), value_type=bool),
            "shoulder_pitch_home_position": ParameterValue(
                LaunchConfiguration("shoulder_pitch_home_position"), value_type=float),
            "elbow_home_position": ParameterValue(
                LaunchConfiguration("elbow_home_position"), value_type=float),
            "end_effector_frame": LaunchConfiguration("end_effector_frame"),
            "wrist_to_grasp_local_z_m": ParameterValue(
                LaunchConfiguration("wrist_to_grasp_local_z_m"), value_type=float),
            "pre_grasp_distance_m": ParameterValue(
                LaunchConfiguration("pre_grasp_distance_m"), value_type=float),
        }],
    )

    # 하위 계층에서 ARM trajectory를 컨트롤러로 전달한다.
    jt_bridge_arm = Node(
        package="gimbal_mani_control",
        executable="jt_command_bridge",
        name="jt_command_bridge_arm",
        output="screen",
        parameters=[
            {"use_sim_time": True},
            {"input_joint_trajectory_topic": "/joint_trajectory_in/arm"},
            {"output_joint_trajectory_topic": "/arm_controller/joint_trajectory"}
        ]
    )

    return LaunchDescription([
        DeclareLaunchArgument("demo_controls", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("shared_pre_grasp", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument(
            "shoulder_pitch_home_position", default_value=str(-pi / 2),
            description="숄더 피치 HOME 각도(rad)"),
        DeclareLaunchArgument(
            "elbow_home_position", default_value=str(pi / 2),
            description="엘보 HOME 각도(rad)"),
        DeclareLaunchArgument("end_effector_frame", default_value="gripper_grasp_frame"),
        DeclareLaunchArgument("wrist_to_grasp_local_z_m", default_value="-0.030"),
        DeclareLaunchArgument(
            "pre_grasp_distance_m", default_value="0.05",
            description="락온 지점과 사전 접근점 사이 거리(m)"),
        arm_upper,
        jt_bridge_arm
    ])
