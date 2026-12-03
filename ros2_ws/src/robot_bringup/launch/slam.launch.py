"""一条命令启动建图：底盘(odom/IMU/EKF) + 雷达 + 雷达静态 TF + slam_toolbox (+ 手柄)

  ros2 launch robot_bringup slam.launch.py
  ros2 launch robot_bringup slam.launch.py teleop:=false       # 不启动手柄
  ros2 launch robot_bringup slam.launch.py rviz:=true          # 同时打开 RViz（需在板子桌面终端里运行）

启动顺序：先给 M0 上电并等它校准完成（雷达振动会让校准失败，可先拔掉雷达），
再插雷达。雷达驱动找不到串口会每 2 秒自动重试，插上后自动连上。

保存地图（另开终端）：
  ros2 run nav2_map_server map_saver_cli -f ~/maps/my_map
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node


def _share(pkg):
    return get_package_share_directory(pkg)


def _setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    actions = []

    # 1. 底盘：odom、IMU、EKF(odom->base_link)、base_link->imu_link
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(_share('serial_bridge_mcu'), 'launch', 'chassis.launch.py')),
        launch_arguments={'quiet': 'true', 'use_madgwick': 'false'}.items(),
    ))

    # 2. 雷达驱动（不带它自己的 rviz）
    #    雷达常在 M0 校准完成后才插上（雷达振动会让 M0 校准失败），
    #    驱动启动时找不到串口会直接退出，所以设置自动重启，插上后 2 秒内自动连上
    actions.append(LifecycleNode(
        package='lslidar_driver', executable='lslidar_driver_node',
        name='lslidar_driver_node', namespace='', output='screen', emulate_tty=True,
        parameters=[os.path.join(_share('lslidar_driver'), 'params', 'lsx10.yaml')],
        respawn=True, respawn_delay=2.0,
    ))

    # 2b. 扫描整形：N10_P 的 /scan 点数每帧变化且为双回波，slam_toolbox 会全部丢弃，
    #     整形为固定 440 点的 /scan_fixed
    actions.append(Node(
        package='robot_bringup', executable='scan_normalizer.py', name='scan_normalizer',
        output='screen',
    ))

    # 3. 雷达安装位置 base_link -> laser_link 由 URDF（robot_description）描述，
    #    随底盘 launch 中的 robot_state_publisher 一起发布。要改雷达位置请改 robot.urdf

    # 4. slam_toolbox：发布 /map 和 map->odom
    try:
        _share('slam_toolbox')
        actions.append(Node(
            package='slam_toolbox', executable='async_slam_toolbox_node',
            name='slam_toolbox', output='screen',
            parameters=[os.path.join(_share('robot_bringup'), 'config', 'slam_toolbox.yaml')],
        ))
    except PackageNotFoundError:
        actions.append(LogInfo(msg='未安装 slam_toolbox，只启动底盘和雷达。安装：'
                                   'sudo apt install ros-humble-slam-toolbox'))

    # 5. RViz
    if arg('rviz').lower() in ('true', '1'):
        actions.append(Node(
            package='rviz2', executable='rviz2', name='rviz2', output='log',
            arguments=['-d', os.path.join(_share('robot_bringup'), 'config', 'slam.rviz')],
        ))

    # 6. 手柄
    if arg('teleop').lower() in ('true', '1'):
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(_share('robot_teleop'), 'launch', 'teleop.launch.py')),
            launch_arguments={'link': arg('link')}.items(),
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('teleop', default_value='true', description='是否启动手柄'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='是否同时打开 RViz（需要桌面环境）'),
        DeclareLaunchArgument('link', default_value='bt', description='手柄连接：bt 或 2.4g'),
        OpaqueFunction(function=_setup),
    ])
