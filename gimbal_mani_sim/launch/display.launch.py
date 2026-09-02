import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    description_share = get_package_share_directory('gimbal_mani_description')
    xacro_path = os.path.join(description_share, 'urdf', 'gimbal_mani.urdf.xacro')
    rviz_path = os.path.join(description_share, 'rviz', 'camera.rviz')

    doc = xacro.process_file(
        xacro_path,
        mappings={'mesh_prefix': 'file://' + description_share})
    robot_desc = doc.toxml()

    robot_state_publisher_node = Node(
        package= 'robot_state_publisher',
        executable= 'robot_state_publisher',
        name= 'robot_state_publisher',
        output= 'screen',
        parameters=[{'robot_description' : robot_desc,
                     'use_sim_time': False
        }]
    )

    joint_state_publisher_gui_node = Node(
        package= 'joint_state_publisher_gui',
        executable= 'joint_state_publisher_gui',
        name= 'joint_state_publisher_gui',
        output= 'screen'
    )

    rviz_node = Node(
        package= 'rviz2',
        executable= 'rviz2',
        name= 'rviz2',
        output= 'screen',
        arguments=['-d', rviz_path]
    )

    return LaunchDescription([
        robot_state_publisher_node,
        joint_state_publisher_gui_node,
        rviz_node
    ])
