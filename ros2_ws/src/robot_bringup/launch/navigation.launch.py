"""一条命令启动导航：底盘(odom/IMU/EKF/URDF) + 雷达 + 扫描整形 + Nav2(地图/AMCL/规划/控制) (+ 手柄)

  ros2 launch robot_bringup navigation.launch.py                      # 用 ~/maps/my_map.yaml
  ros2 launch robot_bringup navigation.launch.py map:=$HOME/maps/room1.yaml
  ros2 launch robot_bringup navigation.launch.py rviz:=true           # 在板子桌面终端里运行

使用：
  1. RViz 里用「2D Pose Estimate」在地图上点出车的实际位置和朝向
  2. 用「2D Goal Pose」（Nav2 Goal）点目标，车自动规划并开过去
  手柄（按住 LB）随时可以接管；两者同时发 /cmd_vel 会抢控制，接管前先取消导航目标。

不要和 slam.launch.py 同时运行（两者都会发布 map->odom）。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node


def _share(pkg):
    return get_package_share_directory(pkg)


def _setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    map_yaml = os.path.expanduser(arg('map'))
    if not os.path.isfile(map_yaml):
        raise RuntimeError('地图文件不存在：%s（先用 slam.launch.py 建图并保存）' % map_yaml)

    actions = []

    # 1. 底盘：odom、IMU、EKF(odom->base_link)、URDF(base_link->各部件)
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(_share('serial_bridge_mcu'), 'launch', 'chassis.launch.py')),
        launch_arguments={'quiet': 'true', 'use_madgwick': 'false'}.items(),
    ))

    # 2. 雷达驱动（找不到串口时每 2 秒重试，方便 M0 校准完再插雷达）
    actions.append(LifecycleNode(
        package='lslidar_driver', executable='lslidar_driver_node',
        name='lslidar_driver_node', namespace='', output='screen', emulate_tty=True,
        parameters=[os.path.join(_share('lslidar_driver'), 'params', 'lsx10.yaml')],
        respawn=True, respawn_delay=2.0,
    ))

    # 3. 扫描整形 /scan -> /scan_fixed（N10_P 原始数据 AMCL/costmap 处理不了）
    actions.append(Node(
        package='robot_bringup', executable='scan_normalizer.py', name='scan_normalizer',
        output='screen',
    ))

    # 4. Nav2：map_server + amcl + 规划/控制/恢复/速度平滑（输出 /cmd_vel）
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(_share('nav2_bringup'), 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': map_yaml,
            'params_file': os.path.join(_share('robot_bringup'), 'config', 'nav2.yaml'),
            'use_sim_time': 'false',
            'autostart': 'true',
            'use_composition': 'False',
            'slam': 'False',
        }.items(),
    ))

    # 5. RViz
    if arg('rviz').lower() in ('true', '1'):
        actions.append(Node(
            package='rviz2', executable='rviz2', name='rviz2', output='log',
            arguments=['-d', os.path.join(_share('robot_bringup'), 'config', 'nav.rviz')],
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
        DeclareLaunchArgument('map', default_value=os.path.expanduser('~/maps/my_map.yaml'),
                              description='地图 yaml 文件'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='是否同时打开 RViz（需要桌面环境）'),
        DeclareLaunchArgument('teleop', default_value='true', description='是否启动手柄'),
        DeclareLaunchArgument('link', default_value='bt', description='手柄连接：bt 或 2.4g'),
        OpaqueFunction(function=_setup),
    ])
