"""发布机器人模型：robot_state_publisher 读取 URDF，发布 base_link 到各部件的 TF。

  ros2 launch robot_description description.launch.py

驱动轮关节角度来自 /joint_states（由 mcu_serial_node 根据编码器发布）。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    urdf_path = os.path.join(
        get_package_share_directory('robot_description'), 'urdf', 'robot.urdf')
    with open(urdf_path, 'r', encoding='utf-8') as f:
        robot_description = f.read()

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),
    ])
