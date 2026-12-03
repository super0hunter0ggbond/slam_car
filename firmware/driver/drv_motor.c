/**
 * AT4950驱动移植，2026-11-05。
 * 来源：26H/car/UserCode/UserDrives/at4950.c/h、UserApp/pid_app.c。
 * 保留原双PWM比较值逻辑与左右方向，适配当前32MHz/10kHz计数范围。
 */
#include "drv_motor.h"
#include "ti_msp_dl_config.h"

static GPTIMER_Regs *const drv_motor_timers[DRV_MOTOR_COUNT] = {
    PWM_0_INST, PWM_1_INST
};
/* 按左轮、右轮排列，方向根据实车测试校正；右轮经双轮同向开环测试确认接线方向与左轮相反。
 * 整车前后方向反转，两路在校正值基础上再统一取反。 */
static const bool drv_motor_reverse[DRV_MOTOR_COUNT] = {false, true};
static int16_t drv_motor_pwm[DRV_MOTOR_COUNT];

static bool drv_motor_valid(drv_motor_id_t motor)
{
    return (unsigned int) motor < (unsigned int) DRV_MOTOR_COUNT;
}

static int16_t drv_motor_limit(int16_t pwm)
{
    if (pwm > DRV_MOTOR_PWM_MAX) {
        return DRV_MOTOR_PWM_MAX;
    }
    if (pwm < -DRV_MOTOR_PWM_MAX) {
        return -DRV_MOTOR_PWM_MAX;
    }
    return pwm;
}

static uint32_t drv_motor_compare(GPTIMER_Regs *timer, uint16_t original)
{
    /* 原周期1000，本周期由生成配置决定，四舍五入保持原占比。 */
    uint32_t period = DL_Timer_getLoadValue(timer) + 1U;
    return ((uint32_t) original * period + 500U) / 1000U;
}

bool drv_motor_set_pwm(drv_motor_id_t motor, int16_t pwm)
{
    if (!drv_motor_valid(motor)) {
        return false;
    }
    pwm = drv_motor_limit(pwm);
    drv_motor_pwm[motor] = pwm;
    int16_t physical = drv_motor_reverse[motor] ? (int16_t) -pwm : pwm;
    uint16_t cc0 = DRV_MOTOR_PWM_MAX;
    uint16_t cc1 = DRV_MOTOR_PWM_MAX;
    if (physical < 0) {
        cc0 = (uint16_t) -physical;
        cc1 = 1U;
    } else if (physical > 0) {
        cc0 = 1U;
        cc1 = (uint16_t) physical;
    }
    GPTIMER_Regs *timer = drv_motor_timers[motor];
    DL_Timer_setCaptureCompareValue(timer, drv_motor_compare(timer, cc0), DL_TIMER_CC_0_INDEX);
    DL_Timer_setCaptureCompareValue(timer, drv_motor_compare(timer, cc1), DL_TIMER_CC_1_INDEX);
    return true;
}

bool drv_motor_set_pair(int16_t left, int16_t right)
{
    bool left_ok = drv_motor_set_pwm(DRV_MOTOR_LEFT, left);
    bool right_ok = drv_motor_set_pwm(DRV_MOTOR_RIGHT, right);
    return left_ok && right_ok;
}

void drv_motor_stop(void)
{
    (void) drv_motor_set_pair(0, 0);
}

void drv_motor_init(void)
{
    drv_motor_stop();
    DL_Timer_startCounter(PWM_0_INST);
    DL_Timer_startCounter(PWM_1_INST);
}

int16_t drv_motor_get_pwm(drv_motor_id_t motor)
{
    if (!drv_motor_valid(motor)) {
        return 0;
    }
    return drv_motor_pwm[motor];
}
