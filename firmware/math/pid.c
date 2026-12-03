/**
 * 移植来源：26H/car/UserCode/math/pid.c/h，2026-11-05。
 * 保留位置式/增量式、位置式前馈和原清零语义，不访问GPIO或PWM。
 */
#include "pid.h"

void PID_Init(PidTypeDef *pid, uint8_t mode, const float PID[3], float max_out, float max_iout)
{
    if (pid == NULL || PID == NULL) {
        return;
    }
    pid->mode = mode;
    pid->Kp = PID[0];
    pid->Ki = PID[1];
    pid->Kd = PID[2];
    pid->Kf = 0.0f;
    pid->max_out = max_out;
    pid->max_iout = max_iout;
    PID_clear(pid);
}

void PID_SetFeedforward(PidTypeDef *pid, float kf)
{
    if (pid != NULL) {
        pid->Kf = kf;
    }
}

float PID_Calc(PidTypeDef *pid, float ref, float set)
{
    if (pid == NULL) {
        return 0.0f;
    }
    pid->error[2] = pid->error[1];
    pid->error[1] = pid->error[0];
    pid->Dbuf[2] = pid->Dbuf[1];
    pid->Dbuf[1] = pid->Dbuf[0];
    pid->set = set;
    pid->fdb = ref;
    pid->error[0] = set - ref;

    if (pid->mode == PID_POSITION) {
        pid->Pout = pid->Kp * pid->error[0];
        pid->Iout += pid->Ki * pid->error[0];
        LimitMax(pid->Iout, pid->max_iout);
        pid->Dbuf[0] = pid->error[0] - pid->error[1];
        pid->Dout = pid->Kd * pid->Dbuf[0];
        pid->Fout = pid->Kf * pid->set;
        pid->out = pid->Pout + pid->Iout + pid->Dout + pid->Fout;
        LimitMax(pid->out, pid->max_out);
    } else if (pid->mode == PID_DELTA) {
        pid->Pout = pid->Kp * (pid->error[0] - pid->error[1]);
        pid->Iout = pid->Ki * pid->error[0];
        pid->Dbuf[0] = pid->error[0] - 2 * pid->error[1] + pid->error[2];
        pid->Dout = pid->Kd * pid->Dbuf[0];
        pid->out += pid->Pout + pid->Iout + pid->Dout;
        LimitMax(pid->out, pid->max_out);
    }
    return pid->out;
}

void PID_clear(PidTypeDef *pid)
{
    if (pid == NULL) {
        return;
    }
    for (int i = 0; i < 3; i++) {
        pid->Dbuf[i] = 0.0f;
        pid->error[i] = 0.0f;
    }
    pid->Pout = 0.0f;
    pid->Iout = 0.0f;
    pid->Dout = 0.0f;
    pid->Fout = 0.0f;
    pid->out = 0.0f;
    pid->fdb = 0.0f;
    pid->set = 0.0f;
}

void pid_reset(PidTypeDef *pid, float p, float i, float d)
{
    if (pid == NULL) {
        return;
    }
    pid->Kp = p;
    pid->Ki = i;
    pid->Kd = d;
    pid->Pout = 0.0f;
    pid->Iout = 0.0f;
    pid->Dout = 0.0f;
    pid->Fout = 0.0f;
    pid->out = 0.0f;
}
