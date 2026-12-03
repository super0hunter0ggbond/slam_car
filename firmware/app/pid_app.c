#include "pid_app.h"
#include "drv_encoder.h"
#include "drv_motor.h"
#include "pid.h"
#include <math.h>

/* 速度环：目标转速绝对值不超过此值时，该轮清除PID状态并停止输出。单位RPM。 */
#define MOTOR_ZERO_TARGET_EPS_RPM 0.5f
/* 速度环总输出限幅±800，单位为电机PWM控制量，不是转速。 */
#define PID_APP_PWM_MAX 800.0f
/* 速度环积分项Iout单独限幅±300，单位同PWM控制量，防止积分过度累积。 */
#define PID_APP_INTEGRAL_MAX 300.0f

/* 角度环输出的单轮纠偏量限幅±50RPM；两轮分别加减该值。
 * 转向优先保留纠偏量，必要时削减实际基础速度，使两轮均不超过±150RPM。 */
#define PID_APP_ANGLE_MAX_RPM 50.0f
/* 角度环积分项Iout单独限幅±6RPM，限制积分造成的持续纠偏量。 */
#define PID_APP_ANGLE_I_MAX_RPM 6.0f
/* 航向误差绝对值不超过0.2°时，清角度积分、纠偏量置0，仍保持基础速度。 */
#define PID_APP_ANGLE_DEADBAND_DEG 0.2f
/* 基础速度请求和单轮目标范围±150RPM；实际基础速度还受转向余量限制。
 * 串口控轮的速度上限在app_drive.c中另行配置，本宏只用于角度模式。 */
#define PID_APP_WHEEL_MAX_RPM 150.0f

/* 角速度环固定每10ms执行一次；Ki/Kd沿用现有PID库的每周期离散增益。 */
#define PID_APP_YAW_RATE_DT_S 0.01f
/* 目标角速度及含前馈的总输出上限，单位°/s。目标超范围时退出本地控制。 */
#define PID_APP_YAW_RATE_MAX_DPS 90.0f
/* 角速度环积分项单独限幅，单位°/s。 */
#define PID_APP_YAW_RATE_I_MAX_DPS 30.0f
/* 累加航向目标相对实际航向最多领先/落后45°，避免积累到180°后反向纠偏。 */
#define PID_APP_YAW_RATE_LEAD_MAX_DEG 45.0f

/* 左轮速度环参数，在此修改上电默认值。 */
volatile PidAppGain_t s_left_gain = {
    .kp = 1.0f,
    .ki = 0.0f,
    .kd = 0.01f,
    .kf = 2.7f,
};

/* 右轮速度环参数，在此修改上电默认值。 */
volatile PidAppGain_t s_right_gain = {
    .kp = 0.10f,
    .ki = 0.0f,
    .kd = 0.01f,
    .kf = 2.7f,
};

/* 角度环参数，在此修改上电默认值。
 * 参考06_pid_angle的5ms参数，按当前10ms周期换算Ki/Kd，需实车调参。 */
volatile PidAppAngleGain_t s_angle_gain = {
    .kp = 1.20f,
    .ki = 0.00f,
    .kd = 0.00f,
};

/* 角速度环参数，与两轮速度环使用相同结构及写法。
 * kp/ki/kd先设0，kf=1让目标角速度直接生成基础角度增量；反馈增益需实车调节。
 * 总输出单位°/s，乘10ms后累加到s_target_yaw。 */
volatile PidAppGain_t s_yaw_rate_gain = {
    .kp = 0.400f,
    .ki = 0.00f,
    .kd = 0.00f,
    .kf = 1.00f,
};

/* 直线测试入口：把s_base_rpm改为30.0f，两轮以30RPM为基础进行角度纠偏。
 * 可以在这里修改上电默认值，也可以在Watch修改这两个变量。 */
volatile float s_base_rpm = 0.0f;     /* 两轮共同基础速度请求，单位RPM，范围-150~150。 */
volatile float s_target_yaw =0.0f;    /* 目标航向，单位度；角速度模式开启后由外环不断累加。 */
volatile float s_angle_direction = 1.0f; /* 纠偏方向，正常1；实车反向纠偏时改-1。 */
volatile float s_target_yaw_rate = 0.0f; /* 目标角速度，单位°/s，范围-90~90；正方向同IMU的yaw。 */

volatile float left_motor_speed;
volatile float right_motor_speed;
PidTypeDef pidLeft;
PidTypeDef pidRight;
PidTypeDef pidAngle;
PidTypeDef pidYawRate;

void PidApp_SpeedInit(void)
{
    const float left_gains[3] = {s_left_gain.kp, s_left_gain.ki, s_left_gain.kd};
    const float right_gains[3] = {s_right_gain.kp, s_right_gain.ki, s_right_gain.kd};
    PidApp_SetSpeed(0.0f, 0.0f);
    PID_Init(&pidLeft, PID_POSITION, left_gains, PID_APP_PWM_MAX, PID_APP_INTEGRAL_MAX);
    PID_Init(&pidRight, PID_POSITION, right_gains, PID_APP_PWM_MAX, PID_APP_INTEGRAL_MAX);
    PID_SetFeedforward(&pidLeft, s_left_gain.kf);
    PID_SetFeedforward(&pidRight, s_right_gain.kf);
}

void PidApp_SetSpeed(float left_rpm, float right_rpm)
{
    left_motor_speed = left_rpm;
    right_motor_speed = right_rpm;
}

void PidApp_SpeedStop(void)
{
    PidApp_SetSpeed(0.0f, 0.0f);
    PID_clear(&pidLeft);
    PID_clear(&pidRight);
    drv_motor_stop();
}

static int16_t PidApp_UpdateWheel(PidTypeDef *pid, PidAppGain_t gain, float feedback_rpm, float target_rpm)
{
    if (!isfinite(target_rpm) || fabsf(target_rpm) <= MOTOR_ZERO_TARGET_EPS_RPM ||
        !isfinite(gain.kp) || !isfinite(gain.ki) ||
        !isfinite(gain.kd) || !isfinite(gain.kf)) {
        PID_clear(pid);
        return 0;
    }
    pid->Kp = gain.kp;
    pid->Ki = gain.ki;
    pid->Kd = gain.kd;
    PID_SetFeedforward(pid, gain.kf);
    float pwm = PID_Calc(pid, feedback_rpm, target_rpm);
    if (!isfinite(pwm)) {
        PID_clear(pid);
        return 0;
    }
    return (int16_t) pwm;
}

void PidApp_SpeedUpdate(void)
{
    drv_encoder_state_t left;
    drv_encoder_state_t right;
    if (!drv_encoder_get_state(DRV_ENCODER_LEFT, &left) ||
        !drv_encoder_get_state(DRV_ENCODER_RIGHT, &right)) {
        PidApp_SpeedStop();
        return;
    }
    int16_t left_pwm = PidApp_UpdateWheel(&pidLeft, s_left_gain, left.motor_rpm, left_motor_speed);
    int16_t right_pwm = PidApp_UpdateWheel(&pidRight, s_right_gain, right.motor_rpm, right_motor_speed);
    (void) drv_motor_set_pair(left_pwm, right_pwm);
}

void PidApp_AngleInit(void)
{
    const float gains[3] = {s_angle_gain.kp, s_angle_gain.ki, s_angle_gain.kd};
    PID_Init(&pidAngle, PID_POSITION, gains, PID_APP_ANGLE_MAX_RPM, PID_APP_ANGLE_I_MAX_RPM);
}

void PidApp_AngleReset(void)
{
    PID_clear(&pidAngle);
}

void PidApp_AngleSetTarget(float base_rpm, float target_yaw)
{
    s_base_rpm = base_rpm;
    s_target_yaw = target_yaw;
}

static float PidApp_NormalizeAngle(float angle)
{
    angle = fmodf(angle, 360.0f);
    if (angle > 180.0f) { angle -= 360.0f; }
    if (angle < -180.0f) { angle += 360.0f; }
    return angle;
}

void PidApp_YawRateInit(void)
{
    const float gains[3] = {s_yaw_rate_gain.kp, s_yaw_rate_gain.ki, s_yaw_rate_gain.kd};
    PID_Init(&pidYawRate, PID_POSITION, gains, PID_APP_YAW_RATE_MAX_DPS,
             PID_APP_YAW_RATE_I_MAX_DPS);
    PID_SetFeedforward(&pidYawRate, s_yaw_rate_gain.kf);
}

void PidApp_YawRateReset(void)
{
    PID_clear(&pidYawRate);
}

bool PidApp_YawRateLoop(float yaw_deg, float yaw_rate_dps)
{
    float target = s_target_yaw_rate, heading = s_target_yaw, base = s_base_rpm;
    PidAppGain_t gain = s_yaw_rate_gain;
    if (!isfinite(target) || fabsf(target) > PID_APP_YAW_RATE_MAX_DPS ||
        !isfinite(heading) || !isfinite(yaw_deg) || !isfinite(yaw_rate_dps) ||
        !isfinite(base) || fabsf(base) > PID_APP_WHEEL_MAX_RPM ||
        !isfinite(gain.kp) || !isfinite(gain.ki) ||
        !isfinite(gain.kd) || !isfinite(gain.kf)) {
        PidApp_YawRateReset();
        return false;
    }
    yaw_deg = PidApp_NormalizeAngle(yaw_deg);
    heading = PidApp_NormalizeAngle(heading);
    pidYawRate.Kp = gain.kp;
    pidYawRate.Ki = gain.ki;
    pidYawRate.Kd = gain.kd;
    PID_SetFeedforward(&pidYawRate, gain.kf);
    if (gain.ki == 0.0f) { pidYawRate.Iout = 0.0f; }
    float previous_i = pidYawRate.Iout;
    float output = PID_Calc(&pidYawRate, yaw_rate_dps, target);
    float unlimited = pidYawRate.Pout + pidYawRate.Iout + pidYawRate.Dout + pidYawRate.Fout;
    if (!isfinite(output) || !isfinite(unlimited) || !isfinite(pidYawRate.Iout)) {
        PidApp_YawRateReset();
        return false;
    }
    float lead = PidApp_NormalizeAngle(heading - yaw_deg) + output * PID_APP_YAW_RATE_DT_S;
    float added_i = pidYawRate.Iout - previous_i;
    /* 总输出或航向领先量饱和时，只允许积分向解除饱和的方向变化。 */
    if ((added_i > 0.0f && (unlimited > PID_APP_YAW_RATE_MAX_DPS ||
                           lead > PID_APP_YAW_RATE_LEAD_MAX_DEG)) ||
        (added_i < 0.0f && (unlimited < -PID_APP_YAW_RATE_MAX_DPS ||
                           lead < -PID_APP_YAW_RATE_LEAD_MAX_DEG))) {
        pidYawRate.Iout = previous_i;
        output = pidYawRate.Pout + previous_i + pidYawRate.Dout + pidYawRate.Fout;
        LimitMax(output, PID_APP_YAW_RATE_MAX_DPS);
        pidYawRate.out = output;
        lead = PidApp_NormalizeAngle(heading - yaw_deg) + output * PID_APP_YAW_RATE_DT_S;
    }
    LimitMax(lead, PID_APP_YAW_RATE_LEAD_MAX_DEG);
    s_target_yaw = PidApp_NormalizeAngle(yaw_deg + lead);
    return true;
}

bool PidApp_AngleLoop(float yaw_deg)
{
    float base = s_base_rpm, target = s_target_yaw, direction = s_angle_direction;
    PidAppAngleGain_t gain = s_angle_gain;
    if (!isfinite(base) || fabsf(base) > PID_APP_WHEEL_MAX_RPM ||
        !isfinite(target) || !isfinite(yaw_deg) ||
        !isfinite(gain.kp) || !isfinite(gain.ki) || !isfinite(gain.kd) ||
        (direction != 1.0f && direction != -1.0f)) {
        PidApp_AngleReset();
        PidApp_SetSpeed(0.0f, 0.0f);
        return false;
    }
    target = PidApp_NormalizeAngle(target);
    float error = PidApp_NormalizeAngle(target - PidApp_NormalizeAngle(yaw_deg));
    /* 先计算完整纠偏量，不再按基础速度剩余余量缩小转向输出。 */
    float limit = PID_APP_ANGLE_MAX_RPM < PID_APP_WHEEL_MAX_RPM ?
                  PID_APP_ANGLE_MAX_RPM : PID_APP_WHEEL_MAX_RPM;
    pidAngle.Kp = gain.kp; pidAngle.Ki = gain.ki; pidAngle.Kd = gain.kd;
    pidAngle.Kf = 0.0f;
    pidAngle.max_out = limit;
    pidAngle.max_iout = limit < PID_APP_ANGLE_I_MAX_RPM ? limit : PID_APP_ANGLE_I_MAX_RPM;
    float delta = 0.0f;
    if (fabsf(error) <= PID_APP_ANGLE_DEADBAND_DEG || limit == 0.0f) {
        PidApp_AngleReset();
        pidAngle.error[0] = error;
    } else {
        if (gain.ki == 0.0f) { pidAngle.Iout = 0.0f; }
        /* 误差跨±180°时也按最短角差计算微分，避免凭空出现358°跳变。 */
        pidAngle.error[0] = error - PidApp_NormalizeAngle(error - pidAngle.error[0]);
        /* 参考代码把归一化角差作为目标、反馈设0，沿用现有PID数学库。 */
        delta = PID_Calc(&pidAngle, 0.0f, error);
        if (!isfinite(delta)) {
            PidApp_AngleReset(); PidApp_SetSpeed(0.0f, 0.0f); return false;
        }
    }
    pidAngle.set = target;
    pidAngle.fdb = yaw_deg;
    /* 原通道LEFT是当前物理右轮、RIGHT是当前物理左轮。
     * Z轴向上时正角差需要物理左轮减速、右轮加速。 */
    delta *= direction;
    /* 保留两轮差速，先削减前进/后退的共同分量；不改写用户的s_base_rpm请求值。 */
    float base_limit = PID_APP_WHEEL_MAX_RPM - fabsf(delta);
    LimitMax(base, base_limit);
    PidApp_SetSpeed(base + delta, base - delta);
    return true;
}
