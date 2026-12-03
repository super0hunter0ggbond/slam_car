/**
 * PID纯数学库，移植自26H/car/UserCode/math/pid.c/h，2026-11-05。
 * 保留原接口；硬件输出由driver层负责。
 */
#ifndef PID_H
#define PID_H

#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint8_t mode;
    float Kp, Ki, Kd;
    float Kf;                 /* 仅位置式使用，前馈为Kf乘目标值 */
    float max_out, max_iout;
    float set, fdb;
    float out, Pout, Iout, Dout, Fout;
    float Dbuf[3];
    float error[3];
} PidTypeDef;

enum PID_MODE {
    PID_POSITION = 0,
    PID_DELTA
};

/* 沿用源库限幅宏；参数应为无副作用变量和非负限幅值。 */
#define LimitMax(input, max) \
    do { \
        if ((input) > (max)) { (input) = (max); } \
        else if ((input) < -(max)) { (input) = -(max); } \
    } while (0)

void PID_Init(PidTypeDef *pid, uint8_t mode, const float PID[3], float max_out, float max_iout);
void PID_SetFeedforward(PidTypeDef *pid, float kf);
/* ref为反馈，set为目标；增益为每周期离散增益，应固定周期调用。 */
float PID_Calc(PidTypeDef *pid, float ref, float set);
void PID_clear(PidTypeDef *pid);
/* 沿用原行为：修改三项增益并清输出，不清误差历史或前馈系数。 */
void pid_reset(PidTypeDef *pid, float p, float i, float d);

#endif
