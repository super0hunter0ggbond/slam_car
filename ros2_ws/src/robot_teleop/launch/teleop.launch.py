"""手柄遥控：game_controller_node 读取手柄 -> joy_teleop.py 转换为 /cmd_vel。

  ros2 launch robot_teleop teleop.launch.py            # 蓝牙（默认）
  ros2 launch robot_teleop teleop.launch.py link:=2.4g # 2.4G 接收器

板子上可能同时有两个手柄设备（蓝牙手柄 + 2.4G 接收器），按名字选，避免打开没连手柄的那个。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DEVICE_NAMES = {
    'bt': 'Xbox One S Controller',         # 蓝牙
    '2.4g': 'Xbox 360 Controller',         # 2.4G 接收器（经 xboxdrv）
}


def _setup(context):
    config = LaunchConfiguration('config').perform(context)
    link = LaunchConfiguration('link').perform(context).lower()
    if link not in DEVICE_NAMES:
        raise RuntimeError('link 只能是 bt 或 2.4g，收到：%s' % link)
    return [
        Node(
            package='joy', executable='game_controller_node', name='joy_node',
            output='screen',
            parameters=[config, {'device_name': DEVICE_NAMES[link]}],
        ),
        Node(
            package='robot_teleop', executable='joy_teleop.py', name='joy_teleop',
            output='screen',
            parameters=[config],
            remappings=[('cmd_vel', LaunchConfiguration('cmd_vel_topic'))],
        ),
    ]


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('robot_teleop'), 'config', 'gamepad_diff.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default_config,
                              description='手柄映射配置文件'),
        DeclareLaunchArgument('link', default_value='bt',
                              description='手柄连接方式：bt（蓝牙）或 2.4g（接收器）'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='cmd_vel',
                              description='输出速度话题'),
        OpaqueFunction(function=_setup),
    ])
