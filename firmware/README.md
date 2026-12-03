# MSPM0G3507 底盘固件

> **这是一份按时间顺序累积的工程记录**（207 行，含每轮改动的验证结论），适合排查"某个功能为什么这么写"。
> 想直接编译烧录，看 [../docs/03-固件编译与烧录.md](../docs/03-固件编译与烧录.md)；
> 想了解整体，看 [../README.md](../README.md)。
>
> ⚠️ 本文中的工程路径 `D:\My_Document\01_Project\slam_car\M0\00_Execute_car` 是开发机上的原位置，
> 在本仓库里对应 `firmware/`；`.backups/*.zip` 是作者本地的历史快照，**没有随仓库发布**。
>
> ⚠️ 下文中提到的 `tests/run_*.py`、`tests/mock_*.h`、`tools/chassis_telemetry.py`、`keil/*_build.log`
> **已不在本仓库中**（发布时移除）。它们是当时验证过程的记录，保留原文作为证据，按它们复现需要向作者索取。

---

# 三路串口收发中断

上电基础速度为0RPM，默认启用本地0°角度保持测试，等待IMU静止校准后开始纠偏。M0保留UART2香橙派左右轮速度入口，不再解析旧手柄数据。

三路均为 **115200、8N1、无硬件流控**，主时钟保持 32MHz。

| 应用端口 | 硬件 | TX | RX |
|---|---|---|---|
| DRV_UART_DEBUG | UART1 调试口 | PA8 | PA9 |
| DRV_UART_ORANGEPI_BRIDGE | UART2 香橙派通信口（`orangepi_bridge_uart`） | PB15 | PB16 |
| DRV_UART_WIRELESS | UART3 预留普通串口 | PB12 | PB13 |

引脚依据开发板原理图外设接口表，并经 SysConfig 资源分配校验。板载 CH340E 接 UART0 PA10/PA11；当前三路外设口需从对应排针接入。

## 代码位置

- `driver/drv_uart.c/h`：三路初始化、中断、独立收发队列及错误统计；仅驱动层访问 TI 底层接口。
- `app/app_uart.c/h`：主循环接收分发、回调注册；这里接入调试、视觉、无线模块的业务协议。
- `driver/drv_time.c/h`：SysTick 1ms 时基，用于串口协议组帧和控轮超时，使用最低中断优先级。
- `driver/drv_buzzer.c/h`：PA7 蜂鸣器驱动，高电平有效。上电输出低电平。
- `driver/drv_rgb.c/h`：RGB 灯驱动，PB26 红、PB22 绿、PB27 蓝，低电平点亮。
- `empty.c`：编排串口、底盘、蜂鸣器停止初始化及主循环处理。
- `empty.syscfg`、`ti_msp_dl_config.c/h`：硬件配置；后两个文件由 SysConfig 自动生成。
- Keil 工程中已建立独立 `Driver`、`App` 分组。

## 应用层使用

初始化后，通过 `app_uart_set_rx_handler()` 为需要的端口注册处理函数。处理函数由主循环调用，不在 ISR 内执行；每轮每路最多处理 64 字节。数据块不等同于协议帧，协议拼包由应用层处理。

UART2 处理香橙派速度帧并保留 `hello` 文本回显。UART1、UART3 未注册业务回调，可直接通过 `drv_uart_read()` 读取。已经注册回调的端口由应用分发读取，避免同时直接读取接收队列。

UART2 速度帧固定 11 字节：`AA 55 | 01 | 04 | 序号 | 左 int16 | 右 int16 | CRC16`。左右目标与 CRC 都按小端序，左右目标单位 `0.1 RPM`，有效范围 `-1000..1000`。CRC-16/CCITT-FALSE 覆盖从 `01` 到右轮高字节共 7 字节，初值 `0xFFFF`、多项式 `0x1021`、不反射、无最终异或。例：序号 1、左 `30 RPM`、右 `-30 RPM` 的帧为 `AA 55 01 04 01 2C 01 D4 FE 21 7D`。

串口协议按新车头定义左右：左轮目标送原右通道（PB17/PB18），右轮目标送原左通道（PA26/PA27）。Watch 中 `left_motor_speed`、`right_motor_speed` 仍按原通道命名，对应的 PID 和编码器继续随原通道工作。

首次发双零帧启动串口轮速测试，再每 20 ms 发目标帧。序号每帧加 1，支持 `255 → 0`。重帧、旧帧、越界帧和坏校验帧不刷新超时。250 ms 没有接受新速度帧就停车并退出串口测试，再发非零帧不会起转。UART2为远程控轮入口，有效串口命令会退出本地角度模式；超时停车后必须重新发送双零帧再串口控制。速度帧没有应答，可在 Watch 查看 `app_orangepi_uart_rx.speed_frames`、`app_drive_serial_armed` 及 `left_motor_speed`、`right_motor_speed`。

发送调用 `drv_uart_write(port, data, length)`，返回实际入队字节数。该函数非阻塞：首次主动填硬件 FIFO，后续通过发送中断续传，软件队列空后关闭 TX 中断。未成功入队的尾部数据由应用稍后重试。

每路 RX/TX 环形缓冲区各 256 字节，有效容量各 255 字节；接收满时丢弃新字节并累计 `rx_dropped`。通过 `drv_uart_get_stats()` 获取软件溢出、硬件溢出及其他错误统计。`drv_uart_tx_busy()` 为保守忙状态，接收期间硬件 BUSY 也可能使其返回 true。

`app_uart_init()` 仅在上电时调用一次，其中驱动初始化包含 `SYSCFG_DL_init()`；不要在其他外设初始化之后再次调用，以免重置外设。

## 验证记录

- Keil ArmClang 6.22 编译：0 错误、0 警告；日志 `keil/uart_build.log`。
- 链接映射确认 UART1/2/3 强中断函数被启动向量引用。
- ArmClang `--analyze` 对实际 ARM 目标的 driver/app 静态分析通过，未输出诊断。
- `tests/run_uart_tests.py`：用主机 GCC 对实际 driver/app 源码和模拟 UART 编译，启用 `-Wall -Wextra -Werror -fanalyzer`，三路队列、溢出、回绕、发送重启、PRIMASK 恢复与应用分发均通过。
- 本环境未提供 cppcheck、clang-tidy、lizard，未将这些检查记为已通过。
- 尚未烧录验证。上板时可将各路 TX/RX 分别接串口工具，设置 115200、8N1，验证单字节、二进制数据和三路同时通信。回环测试需在应用层添加处理函数或使用调试器检查接收数据。

## 遥控器迁移至香橙派

已删除 M0 的手柄解析、摇杆映射和 START/LB 按键蜂鸣逻辑。UART3 保留普通收发驱动，不再注册手柄回调。蜂鸣器和 RGB 驱动保留，后续可由独立应用调用；本次未增加香橙派手柄转轮速节点。

## 电机与编码器驱动移植

源项目为 `D:\My_Document\01_Project\26H\car\UserCode`，复用 `UserDrives/at4950.c/h`、`encoder_driver.c/h` 和 `ext_cb.c`，按 `UserApp/pid_app.c` 保留左右方向设置；文件按当前分层规范命名。未移植 PID、任务框架及任务专用里程计。

| 功能 | 引脚 | 对应驱动 |
|---|---|---|
| 左电机 | PA26/PA27，TIMG7 CCP0/CCP1 | driver/drv_motor.c/h |
| 右电机 | PB17/PB18，TIMA1 CCP0/CCP1 | driver/drv_motor.c/h |
| 左编码器 A/B | PB10/PB11 | driver/drv_encoder.c/h |
| 右编码器 A/B | PB4/PB5 | driver/drv_encoder.c/h |

`app/app_drive.c/h` 编排电机与编码器初始化。TIMG0 每 10ms 锁存两轮脉冲增量，主循环消费样本、更新测速和速度环。

电机接口均在主循环调用：

- `drv_motor_set_pwm(DRV_MOTOR_LEFT, pwm)`：设置单轮有符号开环PWM，限幅±999。
- `drv_motor_set_pair(left, right)`：依次设置两轮指令。
- `drv_motor_stop()`：两轮设置停止值。
- `drv_motor_get_pwm(id)`：读取最近一次逻辑指令，返回的不是转速。

经双轮同向开环测试确认右轮接线方向与左轮相反后校正；在此基础上整车前后方向已反转一次，当前电机方向配置为左 `reverse=0`、右 `reverse=1`。PWM 为 10kHz，使用 32MHz 时钟和 3200 计数周期，原 0 到 1000 的比较值等比例换算。底层电机初始化在计数器启动前写入零指令，四通道停止比较值均为 3197。

编码器接口在主循环调用，通过 `drv_encoder_get_state()` 获取周期计数、累计计数、转速、线速度及非法跳变次数。左右轮当前均对原始计数取反输出，与电机整车反向保持一致，使PID反馈极性与输出匹配。1456 PPR 和 6.5cm 轮径沿用源项目。`motor_rpm` 是减速后的输出轴转速。

当前 `app_drive_process()` 已自动调用 `drv_encoder_sample(elapsed_ms)`，不要再从其他位置重复采样，否则会分割脉冲；速度使用实际采样间隔，浮点计算不进入GPIO中断。`drv_encoder_reset()` 清零累计/周期数据并重新读取AB基准；复位编码器后同时重置调用方采样时间以保持首周期一致。

计数达到int32边界后饱和；非法AB跳变只计错误、不计位移。GPIO中断需及时响应，主循环及其他代码不应长时间关中断。GROUP1当前由编码器驱动占用，后续添加其他GROUP1中断源时须统一分发。

验证：Keil `keil/motor_build.log` 为0错误/0警告；`tests/run_drive_tests.py` 通过实际驱动模拟测试，包括PWM方向/换算/限幅/停止、四种AB初值、正反四倍频/非法跳变、1456脉冲测速、原子快照与10ms编排及毫秒回绕。当时的串口/遥控测试回归通过（历史记录），ARM静态分析无诊断。主机MinGW缺少UBSan运行库，未执行UBSan；cppcheck/clang-tidy/lizard仍未执行。

在 Keil Watch 直接添加 `drv_encoder_channels`，展开 `[0].sample`（左轮）和 `[1].sample`（右轮）。勾选 View → Periodic Window Update，按 F5 运行后手动转轮。`total_count` 为累计脉冲，停止后保留。`count` 为约 10 ms 的增量，停止后回到 0。`motor_rpm` 为输出轴 RPM，`speed_mps` 为 m/s。转一圈的脉冲增量绝对值理论约 1456，取决于实际编码器和减速比。修改前基线存于项目根目录 `.backups/motor-port-20261105.zip`。

## PID数学底层库

独立目录 `math/pid.c`、`math/pid.h`，移植自 `D:\My_Document\01_Project\26H\car\UserCode\math`。Keil已新增 `Math` 分组和 `..\math` 头文件路径。

保留 `PidTypeDef`、`PID_POSITION`、`PID_DELTA`、`PID_Init`、`PID_Calc`、`PID_SetFeedforward`、`PID_clear` 和 `pid_reset`。位置式包含积分限幅、输出限幅和 `Kf*set` 前馈；增量式沿用源公式及输出累加限幅，不使用前馈或独立的积分限幅。

调用约定为 `PID_Calc(&pid, 反馈值, 目标值)`，误差=目标−反馈。PID增益是每周期离散增益，未包含dt，应在固定采样周期调用；限幅参数传非负值。`PID_clear` 清历史/输出、保留参数；`pid_reset` 仅修改Kp/Ki/Kd并清输出，沿用源行为，**不清误差历史或Kf**。

数学层提供 PID 计算，`pid_app` 把两轮 PID 输出交给 `drv_motor_set_pair()`。

## 左右轮速度环

在 `app/pid_app.c` 顶部修改 `s_left_gain` 和 `s_right_gain` 两组上电默认值。每组有 `kp`、`ki`、`kd` 和前馈系数 `kf`，也可在 Keil Watch 临时调整。`left_motor_speed`、`right_motor_speed` 显示左右轮目标 RPM。`pidLeft.fdb`、`pidRight.fdb` 可查看非零目标时的 PID 转速反馈，`pidLeft.Fout`、`pidRight.Fout` 是前馈项 `kf × 目标 RPM`。编码器实测输出轴 RPM 位于 `drv_encoder_channels[0/1].sample.motor_rpm`。PWM 输出限幅为 ±800，积分项限幅为 ±300。

速度目标由香橙派下发，协议范围为每轮 −100 到 100 RPM。左右轮按上文的新车头映射；两组 PID 参数保持原样。

每个新采样窗口触发一次位置式 PID。目标绝对值不超过 0.5 RPM 时，该轮清除 PID 状态并停止。主循环积压多个采样窗口时，驱动合并脉冲用于测速，应用清零两轮目标和输出。

`tests/run_pid_tests.py` 数值测试已通过，包含位置式/增量式、多步误差历史、前馈、正负积分/输出限幅、清零/重设和NULL处理；Keil日志见 `keil/pid_build.log`。当前未被app调用的PID函数会被链接器裁剪，接入调用后会正常链接。

## 2026-11-16 移除下位机遥控的验证

- 当前 tests/run_uart_tests.py、tests/run_drive_tests.py 均通过（GCC 严格告警及 -fanalyzer），覆盖串口速度校验/重新同步、UART3 隔离、左右轮映射、250ms 超时停车、双零重新接管及空闲编码器计数。
- Keil 全量重编日志：keil/remove_remote_build.log，0 错误、0 警告，已生成 AXF/HEX。本次尚未烧录实测。
- 修改前源码备份在上一级 .backups/remote-to-orangepi-20261116.zip。

## IMU660RC 设备 ID 最小验证（2026-11-16，历史阶段）

本阶段仅验证 SPI 链路，不初始化加速度/角速度/姿态功能。
依据原理图 H4 的 BMI088 接口引脚接 IMU660RC，使用 SPI1 模式0、8位、MSB优先、1MHz，手动 GPIO 片选。

| IMU660RC 引脚 | M0 引脚 | 原理图排针 |
|---|---|---|
| VCC | 3V3 | H4-3 |
| GND | GND | H4-2 |
| SCL/SPC | PB9 / SCK | H4-8 |
| SDA/SDI | PB8 / MOSI/PICO | H4-10 |
| SA0/SDO | PB7 / MISO/POCI | H4-9 |
| CS | PB6 | H4-11 |

INT2 本阶段不接；PB14 是原 BMI088 的第二片选，本次不使用。模块供电采用逐飞源码标注的 3.3V。

- driver/drv_imu660rc.c/h：发送0x8F，再发送一个空字节读取ID；带有界等待，超时释放片选。
- app/app_imu.c/h：上电等待50ms，然后每500ms读取一次，不新增定时器、不关闭中断。
- 在 Keil Watch 加 app_imu_state；id 应为0x70（十进制112），id_ok应为1，read_count持续增加。read_ok仅说明SPI控制器完成收发，不代表模块存在；判断通过以id_ok为准。
- SPI超时不会覆盖上一次的id，但会将read_ok和id_ok清零，增加error_count。
- 验证：Keil imu_id_build.log 0错误/0警告；tests/run_imu_tests.py、run_uart_tests.py、run_drive_tests.py均通过。尚未烧录和实物验证。

## IMU660RC 六轴原始数据（2026-11-16，读取基础）

接线及SPI配置沿用已实测ID=0x70的版本，无需改线。保留driver/app分层；以下为六轴读取基础，最新零偏校准和姿态解算见后文，当前仍不发送IMU串口数据。

- 参考逐飞 zf_device_imu660rc.c/h 与 [ST LSM6DSV16X 数据手册 DS13510 Rev4](https://www.st.com/resource/en/datasheet/lsm6dsv16x.pdf)。
- 加速度±8g，灵敏度0.244mg/LSB；角速度±2000°/s，灵敏度70mdps/LSB。两路120Hz高性能模式，主循环每10ms检查新数据，最多100次/秒；主循环延迟会降低读取频率。
- 上电50ms检查ID并发全局复位，等30ms后配置及读回核对，再等100ms稳定。等待都用现有毫秒时基，无新增定时器和SPI中断。
- BDU和地址递增已开启；两路数据就绪时，从0x22连续读12字节，先陀螺仪XYZ，后加速度XYZ。只在整帧完成后更新原始数值。
- 每轮先核对ID，防止失接时把全FF当有效数据。通信/配置失败或200ms无新数据时清除data_valid/configured，500ms后重新识别和配置。旧数值保留供排查，不代表仍有效。
- read_count现在统计ID检查次数，正常采样时约每10ms增加；sample_count只统计完整新样本，不因尚未就绪重复计数。
- app_imu_state.raw：acc_x/y/z及gyro_x/y/z原始有符号计数。
- app_imu_state.acc_x_g/acc_y_g/acc_z_g：加速度，单位g，包含重力。
- app_imu_state.gyro_x_dps/gyro_y_dps/gyro_z_dps：角速度，单位°/s，保留原始零偏。
- Watch先确认id_ok=1、configured=1、data_valid=1和sample_count增长，再观察六轴数值。坐标沿模块原生轴，尚未映射为车体坐标。
- 验证：keil/imu_raw_build.log为0错误/0警告；run_imu_tests.py、run_uart_tests.py、run_drive_tests.py均PASS。IMU测试覆盖正负边界、量程读回、每个接收字节超时、原始帧完整提交、单位换算、断连、无新数据、自动重试和计时回绕。新六轴流程尚未烧录实测。

## 零偏校准和Mahony姿态（2026-11-16，当前实现）

- 上电后将车和IMU保持静止约3秒。初始化后连续采集200个有效静止样本（100Hz约2秒），估计三轴陀螺仪均值作为零偏；不扣除加速度中的重力。
- 静止判据：每轴原始角速度不超过3°/s、加速度模长在0.9~1.1g、相对窗口起点加速度向量变化不超过0.03g，窗口内每轴角速度标准差不超过0.25°/s。窗口中采样间隔超过30ms会重新计数。
- 上述判据仅用于拒绝明显运动/振动，不能证明完全静止；很慢的匀速转动仍可能混入偏置，校准时须人为保持静止。
- math/mahony.c/h是独立的六轴四元数Mahony比例反馈模块，app/app_imu.c负责静止校准、扣除陀螺零偏和根据实际采样间隔调用。算法背景参考 [x-io AHRS说明](https://x-io.co.uk/open-source-imu-and-ahrs-algorithms/)。
- 倾角由校准窗口的重力均值初始化，yaw初始化为0。默认重力校正增益APP_IMU_MAHONY_KP=2.0，加速度模长超出0.8~1.2g时暂停重力反馈，仅积分陀螺仪。没有磁力计或外部航向参考，yaw会随时间漂移。
- Watch加app_imu_state，确认calibrated=1、attitude_valid=1，calibration_count到200；roll_deg/pitch_deg/yaw_deg为模块XYZ轴的ZYX欧拉角，单位度，roll/yaw范围[-180,180]、pitch范围[-90,90]。quaternion顺序为w,x,y,z。
- gyro_bias_x_dps/y_dps/z_dps为静止偏置；gyro_x_corrected_dps/y_corrected_dps/z_corrected_dps为扣偏后的角速度。原gyro_x_dps/y_dps/z_dps仍保留未经校准的值。
- 在Watch将app_imu_calibrate_request写1，可重新校准，处理后自动清0；需再次保持静止，yaw重新置0。calibration_restarts记录校准窗口被拒绝/中断的次数。
- 通信故障或200ms无新数据时原始数据、校准和姿态有效标志均失效，恢复后重新校准，旧角度仅留作排查。两个姿态样本间隔超过50ms时不强行积分，attitude_valid清0，attitude_resets增加；下一帧重力合理时重新初始化倾角和yaw=0。
- 所有等待由主循环调度，没有阻塞式校准，没有新增定时器。SPI/PWM/UART/编码器配置不变，未将姿态角接入电机控制或串口上报。
- 验证：Keil imu_attitude_build.log 0错误0警告；Mahony数值测试、IMU模拟集成、UART/drive/PID回归全部通过，均启用GCC严格告警及-fanalyzer。M0软件浮点最坏执行耗时未实测；新校准和角度需下载后实物验证。

## 编码器＋六轴主动合帧上报（2026-11-16）

- 默认UART2每10ms尝试发送36字节V1帧：AA55、类型81h、载荷长度1Dh、序号、flags、打包时间、当前车头左右累计编码器、六轴、编码器/IMU数据年龄及CRC16。
- 完整字段/状态/单位/时间语义/黄金帧/原控轮协议/ROS对接步骤见 [06-协议-上行M0到香橙派.md](../docs/06-协议-上行M0到香橙派.md)。以该文档的36字节格式为准。
- 当时另有一个 `tools/chassis_telemetry.py`（可复用增量解码器 + 只读命令行，不控制电机），**未随仓库发布**；等价实现见 `../ros2_ws/src/serial_bridge_mcu`。
- 线上陀螺仪为校准后的0.01°/s定点量，不是原始LSB；范围−327.68~327.67°/s，溢出置标志。加速度为原始LSB，0.000244g/LSB，保留重力。校准前需看flags，不能把未校准数据用于正常融合。
- 遥测只读编码器和IMU的现有快照。UART整帧入队，空间不足丢整帧；复制开中断，发布队列头为短临界区，不等待发送完成、不补发过期时隙。
- Watch观察app_telemetry_state；app_telemetry_enabled写0暂停。原下行11字节速度命令、左右映射及250ms超时停车不变。
- Keil telemetry_build.log全量重编0错误/0警告；UART含合帧/队列拥堵/下行共存/黄金帧、编码器快照和控轮、IMU、Mahony、PID及Python协议解析回归均PASS。未烧录/实物验证本版主动上报。

## 角度环串速度环与直线测试（2026-11-17）

参考 TI_practice/car_practice_board_A/06_pid_angle/UserApp/pid_app.c，沿用PidApp_AngleInit、PidApp_AngleSetTarget和pidAngle命名；接入当前PID库及10ms节拍，不移植参考项目的TB6612和IMU驱动。

调参入口都在app/pid_app.c：

| 变量 | 含义 |
|---|---|
| s_base_rpm | 两轮共同基础速度，默认0RPM；直线测试可改30.0f |
| s_target_yaw | 目标航向，默认0°，相对本次校准起始航向 |
| s_angle_gain | 角度环kp/ki/kd，当前初值0.8/0.4/0.2 |
| s_left_gain | 原LEFT通道速度环kp/ki/kd/kf，当前物理右轮 |
| s_right_gain | 原RIGHT通道速度环kp/ki/kd/kf，当前物理左轮 |
| s_angle_direction | 纠偏方向，默认+1，仅实测方向相反时改-1 |

- 角度误差按最短角差归一化至[-180,180]，PID输出差速RPM，然后更新两轮速度PID。正角差时，当前物理左轮=base-delta、右轮=base+delta；原通道目标相应为LEFT=base+delta、RIGHT=base-delta。
- 参考项目5ms增益0.8/0.2/0.4，当前10ms按离散积分/微分周期换算为0.8/0.4/0.2；这只是移植初值，不代表本车已调好。角度I项限幅6RPM（对应原Ki0.2乘误差累加限30），差速限幅50RPM；还会根据基础速度到±100RPM的余量缩小差速限幅。
- 角误差≤0.5°时清角度PID积分、差速置0，保持基础速度。两组已有速度PID及PWM±800限幅保持不变。基础速度达到±100时没有差速余量，不适合角度纠偏测试。
- 上电默认app_drive_angle_enable=1；基础速度仍为0，因此静止校准完成前不动作，完成后可原地回到0°。想走直线，把s_base_rpm改为例如30.0f，s_target_yaw保持0.0f。
- C代码也可调用PidApp_AngleSetTarget(30.0f,0.0f)，头文件为pid_app.h。函数只设置角度模式目标，不强制抢占串口。
- left_motor_speed/right_motor_speed是角度环生成的原通道目标，会被每10ms更新；测试基础速度请修改s_base_rpm。
- IMU必须校准、姿态有效、数据年龄≤30ms才允许角度环输出；本地环运行中姿态过期/重建、请求重校准或编码器多窗口积压会锁停，app_drive_angle_enable清0。解决原因后在Watch写1显式重新启用，目标仍相对新的有效航向参考。
- 有效串口速度帧接管后清除本地角度模式，250ms串口失联不会自动恢复本地转动。测试本地角度时停止香橙派速度下发，遥测接收可以继续；若曾被串口接管，再在Watch将app_drive_angle_enable写1。
- Watch：app_drive_angle_enable、app_drive_angle_active、s_base_rpm、s_target_yaw、app_imu_state.yaw_deg、pidAngle、left_motor_speed、right_motor_speed。
- 六轴yaw仍是相对航向，会漂移。实际转向符号、角度参数收敛及直线效果需上板确认；本次未烧录。串口36字节协议不变，不新增串口角度目标命令。

### 角度模式首次启动等待修正（2026-11-17）

用户确认手动将app_drive_angle_enable设1后轮子可转。修正一个可导致首次启动锁死的分支：本地角度环首次成功运行前，10ms采样积压仅保持零输出并继续等待，不撤销已有使能；可在Watch用app_drive_startup_overruns查看命中次数。第一次真正运行后，采样积压仍锁停；串口接管/失联、姿态失效和用户关闭后的规则保持原样，不自动恢复运行。

当前用户设置s_base_rpm=50、s_target_yaw=0、s_angle_gain=0.1/0/0已保留。新固件待重新下载，上电静止校准完成后可进入本地角度模式。angle_startup_build.log为0错误0警告；主机测试覆盖未校准/已校准但首次未运行两种积压等待及运行后锁停。此次尚未上板验证，启动锁死分支是代码核实的可能原因，不能据此确认用户上次究竟由哪一条保护关闭。
