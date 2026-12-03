#ifndef APP_DRIVE_H
#define APP_DRIVE_H

#include <stdbool.h>
#include <stdint.h>

extern volatile bool app_drive_serial_armed;
/* 本地调试模式开关；串口接管后关闭，active也可表示串口三环正在执行。 */
extern volatile bool app_drive_angle_enable;
extern volatile bool app_drive_angle_active;
/* 角速度外环开关，须同时使能本地角度模式；active为程序生成的只读观察状态。 */
extern volatile bool app_drive_yaw_rate_enable;
extern volatile bool app_drive_yaw_rate_active;
extern volatile uint32_t app_drive_startup_overruns; /* 首次启动等待期间积压的处理次数。 */

/* 仅接受0x02：linear单位0.1RPM（±1500），angular单位0.01°/s（±9000）。
 * 首帧须双零；双零立即清状态/零PWM，非零由10ms节拍运行现有三环。 */
bool app_drive_set_serial_twist(uint8_t sequence, int16_t linear, int16_t angular);

/* 系统初始化后调用，初始化电机、编码器和速度环。 */
void app_drive_init(void);
/* 主循环消费 TIMG0 采样结果并更新速度环。 */
void app_drive_process(void);

#endif
