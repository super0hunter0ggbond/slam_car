import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = 'serial_bridge_mcu'


def _flag(context, name):
    return LaunchConfiguration(name).perform(context).lower() in ('true', '1')


def _installed(pkg):
    try:
        get_package_share_directory(pkg)
        return True
    except PackageNotFoundError:
        return False


def _config(name):
    return os.path.join(get_package_share_directory(PKG), 'config', name)


def _setup(context):
    actions = []

    use_ekf = _flag(context, 'use_ekf')
    if use_ekf and not _installed('robot_localization'):
        actions.append(LogInfo(msg='未安装 robot_localization，跳过 EKF。安装：'
                                   'sudo apt install ros-humble-robot-localization'))
        use_ekf = False

    # 底盘节点：启用 EKF 时由 EKF 发布 odom->base_link，底盘节点不再发，避免两个节点抢同一个 TF
    actions.append(Node(
        package=PKG,
        executable='mcu_serial_node',
        name='mcu_serial_node',
        output='screen',
        parameters=[_config('chassis.yaml'), {'publish_tf': not use_ekf},
                    # quiet:=true 时关闭每秒的原始数据打印，配合 imu_monitor.py 使用
                    {'raw_print_period': 0.0} if _flag(context, 'quiet') else {}],
    ))

    # 车体各部件 TF（base_link -> imu_link / laser_link / 车轮等）：
    # 优先用 URDF（robot_description 包）；没有该包时退回只发 imu_link 的静态 TF
    if _flag(context, 'use_urdf') and _installed('robot_description'):
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('robot_description'), 'launch',
                'description.launch.py')),
        ))
    else:
        imu_tf = [LaunchConfiguration(k).perform(context)
                  for k in ('imu_x', 'imu_y', 'imu_z', 'imu_yaw', 'imu_pitch', 'imu_roll')]
        actions.append(Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='imu_static_tf',
            arguments=['--x', imu_tf[0], '--y', imu_tf[1], '--z', imu_tf[2],
                       '--yaw', imu_tf[3], '--pitch', imu_tf[4], '--roll', imu_tf[5],
                       '--frame-id', 'base_link', '--child-frame-id', 'imu_link'],
        ))

    if use_ekf:
        # 融合 /odom 和 /imu/data_raw，输出 /odometry/filtered
        actions.append(Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[_config('ekf.yaml')],
        ))

    if _flag(context, 'use_madgwick'):
        if _installed('imu_filter_madgwick'):
            # 订阅 /imu/data_raw，发布带姿态四元数的 /imu/data
            actions.append(Node(
                package='imu_filter_madgwick',
                executable='imu_filter_madgwick_node',
                name='imu_filter',
                output='screen',
                parameters=[_config('imu_filter.yaml')],
            ))
        else:
            actions.append(LogInfo(msg='未安装 imu_filter_madgwick，跳过姿态解算。安装：'
                                       'sudo apt install ros-humble-imu-filter-madgwick'))
    return actions


def generate_launch_description():
    args = [
        DeclareLaunchArgument('use_ekf', default_value='true',
                              description='是否用 robot_localization EKF 融合轮速和 IMU'),
        DeclareLaunchArgument('use_madgwick', default_value='true',
                              description='是否启动 imu_filter_madgwick 解算 IMU 姿态'),
        DeclareLaunchArgument('use_urdf', default_value='true',
                              description='用 robot_description 的 URDF 发布车体 TF'),
        DeclareLaunchArgument('quiet', default_value='false',
                              description='true 时不在终端打印每秒的原始数据'),
    ]
    # 仅在 use_urdf:=false 时使用。base_link 取两驱动轮轴线中点；
    # 2026-11 改车后 IMU 在其正上方 8cm，正装、x 朝车头（与 URDF 一致）
    imu_defaults = {'imu_x': '0.0', 'imu_y': '0.0', 'imu_z': '0.08',
                    'imu_yaw': '0.0', 'imu_pitch': '0.0', 'imu_roll': '0.0'}
    for name, value in imu_defaults.items():
        args.append(DeclareLaunchArgument(name, default_value=value,
                                          description='base_link -> imu_link 安装参数（米/弧度）'))
    return LaunchDescription(args + [OpaqueFunction(function=_setup)])
