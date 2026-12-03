# 第三方组件说明

本项目**自己写的代码**（`firmware/app`、`firmware/driver`、`firmware/math`、`firmware/tests`、
`ros2_ws/src/robot_bringup`、`robot_description`、`robot_teleop`、`serial_bridge_mcu`）采用
[Apache-2.0](LICENSE)。

下面这些**不在** Apache-2.0 授权范围内，各自遵循原厂许可。仓库要么不含它们，要么只做引用。

---

## 1. 镭神（LSLIDAR）N10_P 雷达驱动

| 项 | 值 |
|---|---|
| 位置 | `ros2_ws/src/Lslidar_ROS2_driver/`（`lslidar_driver`、`lslidar_msgs` 两个包） |
| 来源 | 镭神官方 ROS 2 驱动，版本标注 `LSLIDAR_M10_N10_V2.5.0_221104_ROS2` |
| 许可 | 随厂商发布包提供，`package.xml` 未声明标准 SPDX 许可 |
| 处理 | 原样保留，仅改过 `params/lsx10.yaml`（串口路径、雷达型号）。**再分发前请确认厂商条款**；商用请找镭神获取授权与支持 |

调试时用到的 `pcap` 抓包功能需要 `libpcap-dev`（系统库，BSD 许可）。

---

## 2. TI MSPM0 SDK 2.09.00.00

| 项 | 值 |
|---|---|
| 位置 | **不在仓库里**（`.gitignore` 排除 `source/`、`.metadata/`） |
| 内容 | `source/ti/driverlib`（DriverLib）、`source/third_party/CMSIS`、`source/ti/iqmath` 等 |
| 许可 | TI 的 MSPM0 SDK 许可协议（安装时同意），允许配合 TI 器件使用 |
| 获取 | <https://www.ti.com/tool/MSPM0-SDK> |
| 说明 | 复刻者自行下载后，把 `firmware/` 整个复制到 SDK 根下（步骤见 `docs/02-环境搭建.md` §4.4） |

`firmware/empty.c` 保留了 TI 示例工程的文件头（BSD-3-Clause 声明），这是 SDK 模板自带的，**不要删**。

---

## 3. 厂商资料（`资料/`，不入库）

| 项 | 说明 |
|---|---|
| 内容 | 塔克蓝牙手柄模块资料（SBTCOM1 用户手册、STM32 例程）、正点原子/逐飞风格的外设示例、原理图 PDF |
| 许可 | 各原厂所有，**不可再分发** |
| 处理 | 本地保留在 `M0/资料/`，不随仓库发布。`docs/dev-log/研究发现.md` 里引用了其中页码，属于合理引用 |

原理图 `【原理图】TI-MSPM0G3507.pdf` 同理：本地保留，不入库。

---

## 4. 运行期依赖（apt 包，不入库）

| 包 | 许可 |
|---|---|
| `slam_toolbox` | LGPL-2.1 |
| `navigation2` / `nav2_*` | Apache-2.0（大部分）、LGPL（部分插件） |
| `robot_localization` | BSD-3-Clause |
| `imu_filter_madgwick` | GPL-3.0 |
| `joy` | BSD-3-Clause |
| `ros2` 本体 | Apache-2.0 |

**注意 `imu_filter_madgwick` 是 GPL-3.0**：默认 `chassis.launch.py` 里 `use_madgwick:=true`，本项目实际用 `use_madgwick:=false` 启动（M0 已做 Mahony 姿态解算）。如果要分发含它的二进制镜像，需要评估 GPL 影响。

---

## 5. 算法参考

| 内容 | 出处 |
|---|---|
| Mahony 姿态融合 | <https://x-io.co.uk/open-source-imu-and-ahrs-algorithms/>（`firmware/math/mahony.c` 为独立实现） |
| LSM6DSV16X 寄存器与量程 | ST 数据手册 DS13510 Rev4 |
| PID 结构 | 移植自作者早期的 `26H/car` 项目，非第三方库 |

---

## 6. 如果你要商用

1. 雷达驱动找镭神确认授权；
2. 去掉或替换 `imu_filter_madgwick`（GPL-3.0），或改为进程外调用；
3. TI SDK 按 TI 条款随固件分发（通常允许以目标码形式随产品发布，需保留声明）；
4. 本项目代码为 Apache-2.0，保留 `LICENSE` 与版权声明即可。
