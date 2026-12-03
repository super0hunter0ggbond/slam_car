#ifndef PID_APP_H
#define PID_APP_H
#include <stdbool.h>
#include "pid.h"

typedef struct {
    float kp, ki, kd, kf;
} PidAppGain_t;

typedef struct {
    float kp, ki, kd;
} PidAppAngleGain_t;

/* 与 26H 项目使用相同的 Watch 调参名称。 */
extern volatile PidAppGain_t s_left_gain;
extern volatile PidAppGain_t s_right_gain;
extern volatile float left_motor_speed;
extern volatile float right_motor_speed;
extern volatile PidAppAngleGain_t s_angle_gain;
extern volatile PidAppGain_t s_yaw_rate_gain;
extern volatile float s_base_rpm;
extern volatile float s_target_yaw;
extern volatile float s_target_yaw_rate;
extern volatile float s_angle_direction; /* 正常1；实测反馈方向相反时可改-1。 */
extern PidTypeDef pidLeft, pidRight, pidAngle, pidYawRate;

void PidApp_SpeedInit(void);
/* 由主循环设置目标，单位 RPM。 */
void PidApp_SetSpeed(float left_rpm, float right_rpm);
void PidApp_SpeedUpdate(void);
/* 清除左右目标与控制状态，输出零 PWM。 */
void PidApp_SpeedStop(void);
void PidApp_AngleInit(void);
/* 保留参考项目的设置入口；base单位RPM，target单位度。 */
void PidApp_AngleSetTarget(float base_rpm, float target_yaw);
/* 每10ms在速度环前执行，按当前新车头映射生成原通道目标。 */
bool PidApp_AngleLoop(float yaw_deg);
void PidApp_AngleReset(void);

void PidApp_YawRateInit(void);
void PidApp_YawRateReset(void);
/* 每10ms在角度环之前执行，输入航向(°)和校正后的Z轴角速度(°/s)。
 * 总输出含Kf前馈，积分更新s_target_yaw；失败时由编排层停车并退出本地模式。 */
bool PidApp_YawRateLoop(float yaw_deg, float yaw_rate_dps);

#endif
