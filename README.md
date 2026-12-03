# SLAM 差速小车 —— 香橙派 5 + MSPM0G3507

一台能自己建图、自己导航的两轮差速小车：下位机 **MSPM0G3507** 做电机/编码器/IMU 三环闭环，上位机 **香橙派 5** 跑 **ROS 2 Humble**，用 **slam_toolbox** 建图、**Nav2** 导航。

> 目标读者：想复刻这台车、或接手继续开发的人。从零到能建图约 **半天**（装系统 + 装 ROS + 编译 + 烧录），单纯重新编译烧录约 **30 分钟**。

---

## 1. 它能做什么

| 能力 | 状态 | 说明 |
|---|---|---|
| 底盘速度闭环（轮速 PID + 航向环 + 角速度环） | ✅ 实车 | 100 Hz 遥测上行，36 字节帧 |
| 编码器 + IMU 融合里程计（EKF） | ✅ 实车 | `robot_localization`，odom→base_link |
| 雷达建图（slam_toolbox，5 cm 栅格） | ✅ 实车 | 需经 `scan_normalizer` 整形，见 §6 |
| 已建地图上导航（AMCL + Nav2） | ✅ 实车 | 2026-11-29 通过，参数 `nav2.yaml` |
| 手柄遥控（蓝牙 / 2.4G） | ✅ 实车 | 按住 LB 才动，松开立即停 |
| 低于 45 °/s 的慢速原地转向 | ❓ 未验证 | 见 `docs/05-导航.md` §5 自测方法 |
| 雷达振动下自动完成 IMU 校准 | ❌ 未解决 | 现阶段靠"先上电后插雷达"绕开 |

---

## 2. 系统架构

```
┌──────────────────── 香橙派 5 · Ubuntu 22.04 · ROS 2 Humble ────────────────────┐
│                                                                               │
│  手柄 ──USB/BT──> joy_teleop ────/cmd_vel──┐                                  │
│                                            ▼                                  │
│  雷达 N10_P ──USB──> lslidar_driver ──/scan──> scan_normalizer ──/scan_fixed─┐ │
│                                                                             │ │
│  底盘 ──/odometry,/imu──> ekf_node ──/odometry/filtered, TF odom→base_link──┤ │
│                                                                             ▼ │
│              slam_toolbox（建图）   或   AMCL + Nav2（导航）  ──> /map, TF    │
└───────────────────────────────────┬───────────────────────────────────────────┘
                                    │ UART 115200 8N1，AA 55 帧
                    ┌───────────────┴────────────────┐
                    │  下行 0x02 线速度+角速度 / 0x01  │
                    │  上行 0x81 遥测 36 B @ 100 Hz   │
                    └───────────────┬────────────────┘
┌───────────────────────────────────┴───────────────────────────────────────────┐
│                       MSPM0G3507 · 裸机 · 32 MHz · Keil                        │
│                                                                               │
│  UART2 解帧 → 控制状态机 → 角速度环 → 航向环 → 轮速 PID → PWM(10 kHz)        │
│  编码器 ×2（1456 PPR）        IMU660RC（SPI，200 Hz，Mahony 姿态）            │
└───────────────────────────────────────────────────────────────────────────────┘
```

---

## 3. 仓库结构

```
slam_car/
├─ README.md                 本文件：总览与快速开始
├─ THIRD_PARTY.md            第三方组件来源与许可
├─ docs/                     全部文档，见 §7 索引
│   └─ dev-log/              开发过程记录（决策、验证、测量模板）
├─ firmware/                 MSPM0 固件（Keil 工程 + 分层源码 + 主机侧测试）
│   ├─ app/  driver/  math/  应用层 / 驱动层 / PID·Mahony 算法
│   ├─ keil/                 Keil 工程、启动文件、分散加载
│   ├─ tests/                主机 GCC 模拟测试（不需要硬件）
│   ├─ empty.c  empty.syscfg 主循环与 SysConfig 配置
│   └─ syscfg.bat            SysConfig 命令行封装（供 Keil 预编译调用）
├─ ros2_ws/                  香橙派上的 colcon 工作空间
│   └─ src/
│       ├─ serial_bridge_mcu/  底盘串口桥：协议编解码、EKF、IMU 滤波
│       ├─ lslidar_driver/     镭神雷达驱动（厂商版 2.5.0）
│       ├─ lslidar_msgs/
│       ├─ robot_description/  URDF：各部件安装位置与 TF
│       ├─ robot_teleop/       手柄 → /cmd_vel
│       └─ robot_bringup/      一键建图/导航 launch + 参数 + RViz 配置
└─ tools/                    环境搭建与部署脚本
```

**不入库的东西**（`.gitignore` 已排除，原因见 `docs/02-环境搭建.md`）：

| 目录 | 大小 | 为什么不在仓库里 |
|---|---|---|
| `source/`、`.metadata/` | ~245 MB | TI MSPM0 SDK，需从 TI 官网下载（许可 + 体积） |
| `资料/` | 15.5 MB | 厂商示例与 PDF，版权归属原厂 |
| `build/`、`install/`、`log/` | — | 在 Pi 上生成，且平台相关 |
| `maps/` | — | 记录真实环境，按需自行建立 |

---

## 4. 硬件清单

| 部件 | 型号 / 规格 | 作用 |
|---|---|---|
| 上位机 | 香橙派 5（Orange Pi 5），Ubuntu 22.04 | 跑 ROS 2、建图、导航 |
| 下位机 | TI **MSPM0G3507**（LQFP64，Cortex-M0+，32 MHz） | 电机/编码器/IMU 实时闭环 |
| 激光雷达 | 镭神 **N10_P**（USB 串口，12 m，10 Hz，双回波） | 建图与避障 |
| IMU | **IMU660RC**（ST LSM6DSV16X 兼容，SPI） | 角速度、姿态 |
| 电机 | 带减速箱直流电机 ×2，编码器 **1456 PPR** | 差速驱动 |
| 手柄 | 塔克蓝牙/2.4G 手柄（SBTCOM1 模块） | 遥控 |
| 车身 | 圆形，半径 **0.12 m**，前后万向轮，轮距 **0.2025 m**，轮径 **0.0668 m** | — |

接线、引脚、电源细节见 [`docs/01-硬件与接线.md`](docs/01-硬件与接线.md)。

---

## 5. 快速开始

### 5.1 上位机（香橙派 5）

```bash
# 前置：Ubuntu 22.04，已装 ROS 2 Humble（没装的话见 docs/02-环境搭建.md §2）
git clone <你的仓库地址> ~/slam_car
cd ~/slam_car && ./tools/setup_pi.sh          # 装依赖 + colcon build + 自检

source ~/slam_car/ros2_ws/install/setup.bash
ros2 launch robot_bringup slam.launch.py rviz:=true      # 建图
# 另开终端保存地图
ros2 run nav2_map_server map_saver_cli -f ~/maps/my_map
# 再用地图导航
ros2 launch robot_bringup navigation.launch.py rviz:=true map:=$HOME/maps/my_map.yaml
```

### 5.2 下位机（MSPM0G3507）

```powershell
# 1) 下载 TI MSPM0 SDK 2.09.00.00，解压到任意目录，例如 C:\ti\mspm0_sdk_2_09_00_00
# 2) 把仓库里的 firmware/ 铺进 SDK 根（Keil 的相对路径依赖这个位置）
.\tools\deploy_to_sdk.ps1 -SdkPath C:\ti\mspm0_sdk_2_09_00_00 -RepoPath .
# 3) Keil 打开 <SDK>\firmware\keil\empty_LP_MSPM0G3507_nortos_keil.uvprojx
#    编译 → 烧录（SWD：PA19 SWDIO / PA20 SWCLK）
```

固件编译、SysConfig 生成、Watch 调试变量见 [`docs/03-固件编译与烧录.md`](docs/03-固件编译与烧录.md)。

### 5.3 每次上车的固定顺序（**顺序错了 IMU 校准不过**）

1. 拔掉雷达 USB 线，车平放，别碰。
2. 手柄开机（蓝牙按 HOME；2.4G 先按住 L1 再按 HOME）。
3. 给 M0 上电，等终端出现 `IMU 陀螺仪零偏校准完成，开始发布 IMU`（3~5 秒）。
4. 启动建图/导航，**然后**插上雷达。
5. 全程不要给 M0 断电（重启 ROS 节点不影响 M0）。

---

## 6. 复刻时必须知道的 5 个坑

1. **固件必须放在 SDK 根目录下第 1 层**。Keil 的包含路径是 `..\..\source\...`，`syscfg.bat` 还会从工程目录向上找 `.metadata\product.json`。把 `firmware/` 单独拎出去编译必失败。
2. **雷达原始 `/scan` 不能被 slam_toolbox / AMCL 直接使用**。N10_P 是双回波格式（880 点但角度只按 440 点描述，每帧 439~442 点漂移），直接喂会报 `contains 882 range readings, expected 441` 并丢弃每一帧。本项目用 `scan_normalizer` 整形成固定 440 点的 `/scan_fixed`，所有下游话题都改成 `/scan_fixed`。
3. **建图和导航不能同时跑**。两者都发布 `map → odom`，会互相打架。
4. **`0x02` 下行帧的角速度必须与上行陀螺 `gz` 同号同单位**（0.01 °/s，逆时针为正），否则航向环正反馈飞车。这一点在实车上验证过。
5. **地图文件不在仓库里**。`~/maps/*.yaml` + `*.pgm` 需要自己建图生成，或从原车拷贝。

---

## 7. 文档索引

| 想了解 | 文档 |
|---|---|
| 整体怎么跑起来 | 本文件 §5；[`docs/02-环境搭建.md`](docs/02-环境搭建.md) |
| 接线、引脚、电源 | [`docs/01-硬件与接线.md`](docs/01-硬件与接线.md) |
| 固件怎么编译、烧录、调参 | [`docs/03-固件编译与烧录.md`](docs/03-固件编译与烧录.md) |
| 建图流程与排查 | [`docs/04-建图.md`](docs/04-建图.md) |
| 导航流程与参数 | [`docs/05-导航.md`](docs/05-导航.md) |
| 串口协议（上行 36 B） | [`docs/06-协议-上行M0到香橙派.md`](docs/06-协议-上行M0到香橙派.md) |
| 串口协议（下行 0x02/0x01） | [`docs/07-协议-下行香橙派到M0.md`](docs/07-协议-下行香橙派到M0.md) |
| 车身尺寸、轮距标定 | [`docs/08-参数与标定.md`](docs/08-参数与标定.md) |
| 日常操作（给用车的人） | [`docs/09-日常操作手册.md`](docs/09-日常操作手册.md) |
| 出问题了先看这里 | [`docs/10-故障排查.md`](docs/10-故障排查.md) |
| 为什么这么设计 | [`docs/dev-log/`](docs/dev-log/) |

---

## 8. 主机侧测试（不需要硬件）

固件带一套用主机 GCC 跑的模拟测试，**在 Windows/Linux 上不接板子也能验证逻辑**：

```bash
cd firmware
python tests/run_uart_tests.py       # 三路串口队列、协议解包、CRC
python tests/run_drive_tests.py      # 电机/编码器映射、三环控制、限幅
python tests/run_imu_tests.py        # SPI 时序、零偏校准、姿态
python tests/run_pid_tests.py        # 位置式/增量式 PID
python tests/run_mahony_tests.py     # Mahony 姿态融合
python tests/test_telemetry_codec.py # 36 B 遥测帧编解码
```

需要 PATH 里有 `gcc`（GCC 10+，用到 `-fanalyzer`）。当前状态：6 套全部 PASS（见 `.github/workflows/`）。

---

## 9. 许可与第三方

- 本项目代码：**Apache-2.0**，见 [`LICENSE`](LICENSE)。
- 第三方组件（镭神雷达驱动、TI SDK、TI DriverLib、CMSIS、厂商资料）来源与许可见 [`THIRD_PARTY.md`](THIRD_PARTY.md)，**不在本项目授权范围内**。

---

## 10. 已知不足 / 可以接着做

- [ ] 雷达振动导致 IMU 校准失败：让下位机用时间窗均值判断静止，或给雷达加减振垫。
- [ ] 慢速转向（< 45 °/s）能否稳定，待测；结果决定 Nav2 能否用更小的转向速度。
- [ ] `yaw` 无磁力计参考，长时间会漂移；建图回环后靠 slam_toolbox 纠正。
- [ ] 地图文件未纳入版本管理，建议后续用 `tools/` 里的脚本导出/导入。
- [ ] 缺少仿真（Gazebo）链路，改参数只能上实车验证。
