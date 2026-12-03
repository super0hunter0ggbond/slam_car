# ROS 2 工作空间

香橙派上的 colcon 工作空间，5 个自写/厂商包。**建图和导航算法不在这个 `src/` 里** ——
`slam_toolbox`、`navigation2`、`robot_localization` 是 apt 装的二进制包，位于 `/opt/ros/humble`，
见 [`../docs/02-环境搭建.md`](../docs/02-环境搭建.md) §2。

---

## 编译

```bash
cd ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

`--symlink-install` 让 Python 脚本改动免重编；改 `package.xml` / `CMakeLists.txt` 或增删文件后仍要重新 `colcon build`。

## 包说明

| 包 | 语言 | 干什么 | 关键文件 |
|---|---|---|---|
| `serial_bridge_mcu` | C++ | 串口协议编解码、里程计、IMU 发布、下发速度帧 | `config/chassis.yaml`、`src/mcu_serial_node.cpp` |
| `lslidar_driver` | C++ | 镭神雷达驱动（**厂商代码 2.5.0**，只改了参数） | `params/lsx10.yaml` |
| `lslidar_msgs` | 接口 | 雷达消息定义 | — |
| `robot_description` | 模型 | URDF：各部件安装位置 → TF | `urdf/robot.urdf` |
| `robot_teleop` | Python | 手柄 → `/cmd_vel`，LB 使能 | `config/gamepad_diff.yaml`、`scripts/joy_teleop.py` |
| `robot_bringup` | 配置 | 一键建图/导航 launch、Nav2/slam 参数、RViz 配置、扫描整形 | `launch/`、`config/`、`scripts/scan_normalizer.py` |

## 依赖（apt）

```bash
sudo apt install ros-humble-slam-toolbox ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-robot-localization ros-humble-imu-filter-madgwick ros-humble-joy \
  libpcap-dev libpcl-dev python3-serial
```

完整依赖清单（含 `nav2_rviz_plugins`、`diagnostic_updater` 等）见 [`../docs/02-环境搭建.md`](../docs/02-环境搭建.md) §2.1，或直接：

```bash
cd ~/slam_car/ros2_ws && rosdep install --from-paths src --ignore-src -r -y
```

## 常用命令

```bash
source install/setup.bash
ros2 launch robot_bringup slam.launch.py rviz:=true                    # 建图
ros2 launch robot_bringup navigation.launch.py rviz:=true map:=$HOME/maps/my_map.yaml
ros2 launch serial_bridge_mcu chassis.launch.py                        # 只调底盘（每秒打印原始帧）
ros2 run serial_bridge_mcu imu_monitor.py                              # IMU/EKF 实时监视
ros2 launch robot_teleop teleop.launch.py link:=2.4g                   # 只测手柄
```

## 注意

- **`build/`、`install/`、`log/` 不入库**，它们是本机编译产物且平台相关（`install/setup.sh` 里还写死了本机路径）。
- 换机器时不要拷这三个目录，`colcon build` 重来一遍。
- `scan_normalizer.py` 把雷达双回波 `/scan` 整形成固定 440 点的 `/scan_fixed`，**slam_toolbox / AMCL / 代价地图全部订阅 `/scan_fixed`**，不要改回 `/scan`。
