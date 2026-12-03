#include "ti_msp_dl_config.h"
#include "drv_motor.h"
#include "drv_encoder.h"
#include "drv_time.h"
#include "app_drive.h"
#include "pid_app.h"
#include "app_imu.h"
#include "app_uart.h"
#include <limits.h>
#include <stddef.h>
#include <stdio.h>
#include <math.h>
#include <float.h>
#include <string.h>

/* 测试构建会分别覆盖角速度环默认关闭/开启，不依赖用户源码里的手调默认值。 */
#ifndef APP_DRIVE_YAW_RATE_DEFAULT_ENABLE
#define APP_DRIVE_YAW_RATE_DEFAULT_ENABLE 0
#endif

static uint32_t mock_time_ms;
volatile app_imu_state_t app_imu_state;
volatile bool app_imu_calibrate_request;
uint32_t drv_time_ms(void) { return mock_time_ms; }
void drv_time_init(void) {}
static uint8_t mock_serial_input[256];
static size_t mock_serial_length, mock_serial_offset;
void drv_uart_init(void) { mock_serial_length = mock_serial_offset = 0U; }
size_t drv_uart_read(drv_uart_port_t port, uint8_t *data, size_t capacity)
{
    if (port != DRV_UART_ORANGEPI_BRIDGE) { return 0U; }
    size_t length = mock_serial_length - mock_serial_offset;
    if (length > capacity) { length = capacity; }
    memcpy(data, mock_serial_input + mock_serial_offset, length);
    mock_serial_offset += length;
    return length;
}

GPTIMER_Regs mock_timers[2] = {{3199U, {0, 0}, false}, {3199U, {0, 0}, false}};
GPTIMER_Regs mock_speed_timer;
uint32_t mock_timer_event;
uint32_t mock_primask, mock_gpio_pending, mock_gpio_pins;
uint32_t mock_encoder_priority;
bool mock_encoder_enabled;
void (*mock_on_restore)(void);
void GROUP1_IRQHandler(void);
void TIMG0_IRQHandler(void);

static void test_motor(void)
{
    drv_motor_init();
    assert(mock_timers[0].running && mock_timers[1].running);
    assert(drv_motor_get_pwm(DRV_MOTOR_LEFT) == 0);
    assert(drv_motor_set_pair(300, 300));
    assert(mock_timers[0].cc[0] == 3U && mock_timers[0].cc[1] == 960U);
    assert(mock_timers[1].cc[0] == 960U && mock_timers[1].cc[1] == 3U);
    assert(drv_motor_set_pair(-300, -300));
    assert(mock_timers[0].cc[0] == 960U && mock_timers[0].cc[1] == 3U);
    assert(mock_timers[1].cc[0] == 3U && mock_timers[1].cc[1] == 960U);
    assert(drv_motor_set_pwm(DRV_MOTOR_LEFT, INT16_MIN));
    assert(drv_motor_get_pwm(DRV_MOTOR_LEFT) == -999);
    assert(mock_timers[0].cc[0] == 3197U && mock_timers[0].cc[1] == 3U);
    assert(drv_motor_set_pwm(DRV_MOTOR_RIGHT, INT16_MAX));
    assert(drv_motor_get_pwm(DRV_MOTOR_RIGHT) == 999);
    assert(!drv_motor_set_pwm((drv_motor_id_t) -1, 300));
    assert(!drv_motor_set_pwm(DRV_MOTOR_COUNT, 300));
    assert(drv_motor_set_pair(1, -1));
    assert(mock_timers[0].cc[0] == 3U && mock_timers[0].cc[1] == 3U);
    assert(mock_timers[1].cc[0] == 3U && mock_timers[1].cc[1] == 3U);
    drv_motor_stop();
    for (unsigned int i = 0; i < 2U; i++) {
        assert(mock_timers[i].cc[0] == 3197U && mock_timers[i].cc[1] == 3197U);
    }
}

static void set_ab(unsigned int wheel, uint8_t state)
{
    uint32_t a = wheel == 0U ? ENCODER_ENCODER_LA_PIN : ENCODER_ENCODER_RA_PIN;
    uint32_t b = wheel == 0U ? ENCODER_ENCODER_LB_PIN : ENCODER_ENCODER_RB_PIN;
    uint32_t previous = mock_gpio_pins;
    mock_gpio_pins &= ~(a | b);
    mock_gpio_pins |= ((state & 2U) ? a : 0U) | ((state & 1U) ? b : 0U);
    mock_gpio_pending |= (previous ^ mock_gpio_pins) & (a | b);
    assert(mock_primask == 0U);
    GROUP1_IRQHandler();
    assert(mock_gpio_pending == 0U);
}

static void cycle(unsigned int wheel, bool forward)
{
    const uint8_t positive[] = {1, 3, 2, 0};
    const uint8_t negative[] = {2, 3, 1, 0};
    const uint8_t *sequence = forward ? positive : negative;
    for (unsigned int i = 0; i < 4U; i++) { set_ab(wheel, sequence[i]); }
}

static drv_encoder_state_t read_state(drv_encoder_id_t wheel)
{
    drv_encoder_state_t state;
    assert(drv_encoder_get_state(wheel, &state));
    return state;
}

static void restore_edge(void) { set_ab(1U, 1U); }

static void test_encoder(void)
{
    drv_encoder_init();
    assert(mock_encoder_enabled && mock_encoder_priority == 1U);
    /* 四种初始AB均须从第一个边沿开始计数。 */
    const uint8_t next_positive[] = {1, 3, 0, 2};
    for (uint8_t initial = 0; initial < 4U; initial++) {
        mock_gpio_pins = ((initial & 2U) ? ENCODER_ENCODER_RA_PIN : 0U) |
                         ((initial & 1U) ? ENCODER_ENCODER_RB_PIN : 0U);
        drv_encoder_reset();
        set_ab(1U, next_positive[initial]);
        assert(drv_encoder_sample(10U));
        assert(read_state(DRV_ENCODER_RIGHT).count == -1);
    }
    mock_gpio_pins = 0U;
    drv_encoder_reset();
    cycle(0U, true);
    cycle(1U, true);
    assert(!drv_encoder_sample(0U));
    assert(drv_encoder_sample(10U));
    assert(read_state(DRV_ENCODER_LEFT).count == -4);
    assert(read_state(DRV_ENCODER_RIGHT).count == -4);
    cycle(0U, false);
    cycle(1U, false);
    assert(drv_encoder_sample(10U));
    assert(read_state(DRV_ENCODER_LEFT).count == 4);
    assert(read_state(DRV_ENCODER_RIGHT).count == 4);
    assert(read_state(DRV_ENCODER_LEFT).total_count == 0);
    /* 两位同时跳变不产生位移，记录非法跳变。 */
    set_ab(1U, 3U);
    assert(drv_encoder_sample(10U));
    assert(read_state(DRV_ENCODER_RIGHT).count == 0);
    assert(read_state(DRV_ENCODER_RIGHT).invalid_transitions == 1U);
    /* 重置时AB非零，下一边沿不能漏计。 */
    drv_encoder_reset();
    set_ab(1U, 2U);
    assert(drv_encoder_sample(10U));
    assert(read_state(DRV_ENCODER_RIGHT).count == -1);
    set_ab(1U, 0U);
    drv_encoder_reset();
    for (unsigned int i = 0; i < 364U; i++) { cycle(1U, true); }
    assert(drv_encoder_sample(1000U));
    drv_encoder_state_t state = read_state(DRV_ENCODER_RIGHT);
    assert(state.count == -1456 && state.total_count == -1456);
    assert(state.motor_rpm > -60.001f && state.motor_rpm < -59.999f);
    assert(state.speed_mps > -0.2043f && state.speed_mps < -0.2041f);
    /* 临界区退出后到达的边沿必须留给下一采样，不被清零覆盖。 */
    drv_encoder_reset();
    cycle(1U, true);
    mock_on_restore = restore_edge;
    assert(drv_encoder_sample(10U));
    assert(read_state(DRV_ENCODER_RIGHT).count == -4);
    assert(drv_encoder_sample(10U));
    assert(read_state(DRV_ENCODER_RIGHT).count == -1);
    mock_primask = 1U;
    assert(drv_encoder_sample(10U));
    drv_encoder_reset();
    assert(mock_primask == 1U);
    mock_primask = 0U;
    assert(!drv_encoder_get_state(DRV_ENCODER_COUNT, &state));
    assert(!drv_encoder_get_state((drv_encoder_id_t) -1, &state));
    assert(!drv_encoder_get_state(DRV_ENCODER_LEFT, NULL));
}

static void speed_tick(void)
{
    mock_timer_event = DL_TIMER_IIDX_ZERO;
    TIMG0_IRQHandler();
}

static void set_angle_feedback(float yaw);

static void test_serial_drive(void)
{
    mock_gpio_pins = 0U; mock_time_ms = 1000U;
    app_imu_state = (app_imu_state_t) {0}; app_imu_calibrate_request = false;
    s_angle_gain = (PidAppAngleGain_t) {.kp = 1.0f};
    s_yaw_rate_gain = (PidAppGain_t) {.kf = 1.0f};
    s_angle_direction = 1.0f;
    PidApp_AngleSetTarget(0.0f, 0.0f); s_target_yaw_rate = 0.0f;
    app_drive_init();
    drv_encoder_snapshot_t snapshot;
    assert(drv_encoder_get_snapshot(&snapshot) && !snapshot.valid);
    cycle(1U, true); speed_tick(); app_drive_process();
    assert(read_state(DRV_ENCODER_RIGHT).total_count == -4);
    assert(drv_encoder_get_snapshot(&snapshot) && snapshot.valid);
    assert(snapshot.t_ms == 1000U && snapshot.periods == 1U && snapshot.sample_id == 1U);
    assert(snapshot.channel[DRV_ENCODER_RIGHT].total_count == -4);
    assert(!drv_encoder_get_snapshot(NULL));
    assert(!app_drive_set_serial_twist(254U, 300, -3000));
    /* 未完成校准也能接收双零启用，非零控制必须等有效IMU。 */
    assert(app_drive_set_serial_twist(255U, 0, 0));
    assert(!app_drive_set_serial_twist(0U, 1501, 0));
    assert(!app_drive_set_serial_twist(0U, 0, 9001));
    assert(!app_drive_set_serial_twist(0U, -1501, 0));
    assert(!app_drive_set_serial_twist(0U, 0, -9001));
    set_angle_feedback(0.0f);
    assert(app_drive_set_serial_twist(0U, 300, -3000));
    speed_tick(); app_drive_process();
    assert(s_base_rpm == 30.0f && s_target_yaw_rate == -30.0f);
    assert(fabsf(left_motor_speed - 29.7f) < 0.002f);
    assert(fabsf(right_motor_speed - 30.3f) < 0.002f);
    assert(app_drive_yaw_rate_active && app_drive_angle_active && !app_drive_angle_enable);

    mock_time_ms += 249U; set_angle_feedback(0.0f);
    assert(!app_drive_set_serial_twist(0U, 0, 0));
    app_drive_process(); assert(app_drive_serial_armed);
    mock_time_ms++; set_angle_feedback(0.0f);
    assert(!app_drive_set_serial_twist(1U, 300, -3000));
    assert(!app_drive_serial_armed && !app_drive_yaw_rate_active);
    assert(s_base_rpm == 0.0f && s_target_yaw_rate == 0.0f);
    assert(drv_motor_get_pwm(DRV_MOTOR_LEFT) == 0 && drv_motor_get_pwm(DRV_MOTOR_RIGHT) == 0);

    assert(app_drive_set_serial_twist(10U, 0, 0));
    assert(app_drive_set_serial_twist(11U, 1500, 9000));
    speed_tick(); app_drive_process();
    assert(s_base_rpm == 150.0f && s_target_yaw_rate == 90.0f);
    assert(left_motor_speed == 150.0f && right_motor_speed < 150.0f);
    assert(app_drive_set_serial_twist(12U, -1500, -9000));
    speed_tick(); app_drive_process(); speed_tick(); app_drive_process();
    assert(s_base_rpm == -150.0f && s_target_yaw_rate == -90.0f);
    assert(left_motor_speed == -150.0f && right_motor_speed > -150.0f);
    /* 双零在接收时立即停车，不等下一次10ms控制窗口。 */
    assert(app_drive_set_serial_twist(13U, 0, 0));
    assert(left_motor_speed == 0.0f && right_motor_speed == 0.0f);
    assert(pidLeft.out == 0.0f && pidRight.out == 0.0f && pidAngle.out == 0.0f && pidYawRate.out == 0.0f);
    assert(drv_motor_get_pwm(DRV_MOTOR_LEFT) == 0 && drv_motor_get_pwm(DRV_MOTOR_RIGHT) == 0);
    speed_tick(); speed_tick(); app_drive_process();
    assert(!app_drive_serial_armed && !app_drive_set_serial_twist(14U, 300, 0));
}

static void test_angle_pid(void)
{
    s_angle_gain = (PidAppAngleGain_t) {.kp = 1.0f};
    s_angle_direction = 1.0f;
    PidApp_AngleSetTarget(0.0f, 0.0f);
    PidApp_AngleInit();
    assert(PidApp_AngleLoop(10.0f));
    assert(left_motor_speed == -10.0f && right_motor_speed == 10.0f);
    assert(pidAngle.fdb == 10.0f && pidAngle.set == 0.0f);
    assert(PidApp_AngleLoop(-10.0f));
    assert(left_motor_speed == 10.0f && right_motor_speed == -10.0f);
    PidApp_AngleSetTarget(0.0f, 179.0f);
    assert(PidApp_AngleLoop(-179.0f) && pidAngle.error[0] == -2.0f);
    PidApp_AngleSetTarget(0.0f, -179.0f);
    assert(PidApp_AngleLoop(179.0f) && pidAngle.error[0] == 2.0f);
    PidApp_AngleSetTarget(0.0f, 730.0f);
    assert(PidApp_AngleLoop(-720.0f) && left_motor_speed == 10.0f);
    PidApp_AngleSetTarget(0.0f, 0.0f);
    assert(PidApp_AngleLoop(0.1f) && left_motor_speed == 0.0f && right_motor_speed == 0.0f);
    assert(pidAngle.Iout == 0.0f && pidAngle.out == 0.0f);
    PidApp_AngleSetTarget(140.0f, 90.0f);
    assert(PidApp_AngleLoop(0.0f) && left_motor_speed == 150.0f && right_motor_speed == 50.0f);
    PidApp_AngleSetTarget(-140.0f, -90.0f);
    assert(PidApp_AngleLoop(0.0f) && left_motor_speed == -150.0f && right_motor_speed == -50.0f);
    PidApp_AngleSetTarget(150.0f, 90.0f);
    assert(PidApp_AngleLoop(0.0f) && left_motor_speed == 150.0f && right_motor_speed == 50.0f);
    /* 满基础速度也要保留20RPM纠偏，先将实际基础速度削为130RPM。 */
    PidApp_AngleSetTarget(150.0f, 20.0f);
    assert(PidApp_AngleLoop(0.0f) && left_motor_speed == 150.0f && right_motor_speed == 110.0f);
    assert(s_base_rpm == 150.0f && pidAngle.out == 20.0f);
    PidApp_AngleSetTarget(-150.0f, 20.0f);
    assert(PidApp_AngleLoop(0.0f) && left_motor_speed == -110.0f && right_motor_speed == -150.0f);
    PidApp_AngleSetTarget(150.0f, -20.0f);
    assert(PidApp_AngleLoop(0.0f) && left_motor_speed == 110.0f && right_motor_speed == 150.0f);
    PidApp_AngleSetTarget(150.0f, 0.0f);
    assert(PidApp_AngleLoop(0.0f) && left_motor_speed == 150.0f && right_motor_speed == 150.0f);
    PidApp_AngleSetTarget(0.0f, 10.0f);
    s_angle_gain = (PidAppAngleGain_t) {.ki = 1.0f};
    PidApp_AngleInit();
    for (unsigned int i = 0; i < 20U; i++) { assert(PidApp_AngleLoop(0.0f)); }
    assert(pidAngle.Iout == 6.0f && left_motor_speed == 6.0f);
    s_angle_gain.ki = 0.0f;
    assert(PidApp_AngleLoop(0.0f) && pidAngle.Iout == 0.0f && left_motor_speed == 0.0f);
    s_angle_gain = (PidAppAngleGain_t) {.kd = 1.0f};
    PidApp_AngleSetTarget(0.0f, 0.0f);
    PidApp_AngleInit();
    assert(PidApp_AngleLoop(179.0f));
    assert(PidApp_AngleLoop(-179.0f) && pidAngle.Dout == -2.0f);
    s_angle_gain = (PidAppAngleGain_t) {.kp = 1.0f};
    s_angle_direction = -1.0f;
    PidApp_AngleInit(); PidApp_AngleSetTarget(0.0f, 10.0f);
    assert(PidApp_AngleLoop(0.0f) && left_motor_speed == -10.0f);
    assert(!PidApp_AngleLoop(NAN) && left_motor_speed == 0.0f);
    PidApp_AngleSetTarget(150.1f, 0.0f); assert(!PidApp_AngleLoop(0.0f));
    PidApp_AngleSetTarget(-150.1f, 0.0f); assert(!PidApp_AngleLoop(0.0f));
    PidApp_AngleSetTarget(0.0f, NAN); assert(!PidApp_AngleLoop(0.0f));
    s_angle_direction = 0.0f;
    PidApp_AngleSetTarget(0.0f, 0.0f); assert(!PidApp_AngleLoop(0.0f));
    s_angle_direction = 1.0f;
}

static void set_angle_feedback(float yaw)
{
    app_imu_state.id_ok = app_imu_state.configured = app_imu_state.data_valid = true;
    app_imu_state.calibrated = app_imu_state.attitude_valid = true;
    app_imu_state.yaw_deg = yaw;
    app_imu_state.last_sample_ms = mock_time_ms;
}

static void test_angle_drive(void)
{
    mock_gpio_pins = 0U; mock_time_ms = 1000U;
    app_imu_state = (app_imu_state_t) {0}; app_imu_calibrate_request = false;
    s_angle_gain = (PidAppAngleGain_t) {.kp = 1.0f};
    s_angle_direction = 1.0f;
    PidApp_AngleSetTarget(0.0f, 0.0f);
    app_drive_init();
    app_drive_yaw_rate_enable = false;
    /* 初次校准等待期间积压，仍保持停车，但不能永久撤销上电使能。 */
    speed_tick(); speed_tick(); app_drive_process();
    assert(app_drive_angle_enable && !app_drive_angle_active && app_drive_startup_overruns == 1U);
    assert(drv_motor_get_pwm(DRV_MOTOR_LEFT) == 0 && drv_motor_get_pwm(DRV_MOTOR_RIGHT) == 0);
    speed_tick(); app_drive_process();
    assert(app_drive_angle_enable && !app_drive_angle_active);
    assert(drv_motor_get_pwm(DRV_MOTOR_LEFT) == 0 && drv_motor_get_pwm(DRV_MOTOR_RIGHT) == 0);
    set_angle_feedback(10.0f); app_imu_state.calibrated = false;
    speed_tick(); app_drive_process(); assert(!app_drive_angle_active);
    app_imu_state.calibrated = true;
    speed_tick(); speed_tick(); app_drive_process();
    assert(app_drive_angle_enable && !app_drive_angle_active && app_drive_startup_overruns == 2U);
    speed_tick(); app_drive_process();
    assert(app_drive_angle_active && left_motor_speed == -10.0f && right_motor_speed == 10.0f);
    assert(drv_motor_get_pwm(DRV_MOTOR_LEFT) < 0 && drv_motor_get_pwm(DRV_MOTOR_RIGHT) > 0);
    /* 首次串口非零无权接管；合法零帧接管，超时也不能自动恢复角度环。 */
    assert(!app_drive_set_serial_twist(1U, 100, 100) && app_drive_angle_active);
    assert(app_drive_set_serial_twist(1U, 0, 0));
    assert(!app_drive_angle_enable && !app_drive_angle_active);
    assert(app_drive_set_serial_twist(2U, 100, 100));
    speed_tick(); app_drive_process(); assert(left_motor_speed == 10.0f && right_motor_speed == 10.0f);
    mock_time_ms += 250U; set_angle_feedback(10.0f);
    speed_tick(); app_drive_process();
    assert(!app_drive_serial_armed && !app_drive_angle_enable && !app_drive_angle_active);
    assert(drv_motor_get_pwm(DRV_MOTOR_LEFT) == 0 && drv_motor_get_pwm(DRV_MOTOR_RIGHT) == 0);
    app_drive_angle_enable = true;
    speed_tick(); app_drive_process(); assert(app_drive_angle_active);
    mock_time_ms += 31U; app_drive_process();
    assert(!app_drive_angle_enable && !app_drive_angle_active && left_motor_speed == 0.0f);
    set_angle_feedback(10.0f); speed_tick(); app_drive_process(); assert(!app_drive_angle_active);
    app_drive_angle_enable = true; speed_tick(); app_drive_process(); assert(app_drive_angle_active);
    app_imu_state.attitude_resets++; app_drive_process();
    assert(!app_drive_angle_active && !app_drive_angle_enable);
    app_drive_angle_enable = true; speed_tick(); app_drive_process(); assert(app_drive_angle_active);
    app_imu_calibrate_request = true; app_drive_process();
    assert(!app_drive_angle_active && !app_drive_angle_enable);
    app_imu_calibrate_request = false;
    app_drive_angle_enable = true; speed_tick(); app_drive_process(); assert(app_drive_angle_active);
    speed_tick(); speed_tick(); app_drive_process();
    assert(!app_drive_angle_active && !app_drive_angle_enable && !app_drive_serial_armed);
    assert(drv_motor_get_pwm(DRV_MOTOR_LEFT) == 0 && drv_motor_get_pwm(DRV_MOTOR_RIGHT) == 0);
    /* 毫秒计数回绕不把新鲜姿态误判成过期。 */
    mock_time_ms = UINT32_MAX - 10U; app_drive_init(); app_drive_yaw_rate_enable = false;
    set_angle_feedback(1.0f);
    mock_time_ms += 20U; speed_tick(); app_drive_process(); assert(app_drive_angle_active);
}

static bool near(float actual, float expected)
{
    return fabsf(actual - expected) < 0.002f;
}

static void test_turn_priority_limits(void)
{
    s_angle_gain = (PidAppAngleGain_t) {.kp = 1.0f};
    /* 扫描前后退、正负转向及方向反转：始终保留纠偏差速，先削减共同速度。 */
    for (int direction = -1; direction <= 1; direction += 2) {
        s_angle_direction = (float) direction;
        for (int base = -150; base <= 150; base += 5) {
            for (int error = -180; error <= 180; error += 5) {
                PidApp_AngleInit();
                PidApp_AngleSetTarget((float) base, (float) error);
                assert(PidApp_AngleLoop(0.0f));
                assert(fabsf(left_motor_speed) <= 150.0f && fabsf(right_motor_speed) <= 150.0f);
                float applied_base = (left_motor_speed + right_motor_speed) * 0.5f;
                float applied_delta = (left_motor_speed - right_motor_speed) * 0.5f;
                assert(near(applied_delta, pidAngle.out * direction));
                assert(fabsf(applied_base) <= fabsf((float) base));
                assert(applied_base * base >= 0.0f && s_base_rpm == (float) base);
                if (fabsf((float) base) + fabsf(applied_delta) <= 150.0f) {
                    assert(near(applied_base, (float) base));
                } else {
                    assert(fabsf(left_motor_speed) == 150.0f || fabsf(right_motor_speed) == 150.0f);
                }
            }
        }
    }
    s_angle_direction = 1.0f;
}

static void test_yaw_rate_pid(void)
{
    s_base_rpm = 0.0f;
    s_target_yaw = 0.0f;
    s_target_yaw_rate = 30.0f;
    s_yaw_rate_gain = (PidAppGain_t) {.kf = 1.0f};
    PidApp_YawRateInit();
    /* 理想航向跟随下，30°/s每10ms增加0.3°，持续1秒应增加30°。 */
    for (unsigned int i = 0; i < 100U; i++) {
        assert(PidApp_YawRateLoop(s_target_yaw, 30.0f));
    }
    assert(near(s_target_yaw, 30.0f));
    assert(pidYawRate.set == 30.0f && pidYawRate.fdb == 30.0f && pidYawRate.Fout == 30.0f);
    s_target_yaw = 0.0f; s_target_yaw_rate = -30.0f;
    PidApp_YawRateReset();
    for (unsigned int i = 0; i < 100U; i++) {
        assert(PidApp_YawRateLoop(s_target_yaw, -30.0f));
    }
    assert(near(s_target_yaw, -30.0f));
    /* 连续转动多圈，目标始终归一化，跨±180°的角度环误差不反向跳变。 */
    s_target_yaw = 179.8f; s_target_yaw_rate = 30.0f;
    assert(PidApp_YawRateLoop(179.8f, 30.0f) && near(s_target_yaw, -179.9f));
    s_angle_gain = (PidAppAngleGain_t) {.kp = 1.0f};
    s_angle_direction = 1.0f; PidApp_AngleInit();
    assert(PidApp_AngleLoop(179.8f) && near(pidAngle.error[0], 0.3f));
    s_target_yaw = -179.8f; s_target_yaw_rate = -30.0f;
    assert(PidApp_YawRateLoop(-179.8f, -30.0f) && near(s_target_yaw, 179.9f));
    assert(PidApp_AngleLoop(-179.8f) && near(pidAngle.error[0], -0.3f));
    s_target_yaw = 0.0f; s_target_yaw_rate = 90.0f;
    for (unsigned int i = 0; i < 1200U; i++) {
        assert(PidApp_YawRateLoop(s_target_yaw, 90.0f));
        assert(s_target_yaw >= -180.0f && s_target_yaw <= 180.0f);
    }
    assert(near(s_target_yaw, 0.0f));
    /* 目标前馈与反馈修正统一走已有PID：30 + 0.5*(30-10) = 40°/s。 */
    s_target_yaw = 0.0f; s_target_yaw_rate = 30.0f;
    s_yaw_rate_gain.kp = 0.5f; PidApp_YawRateInit();
    assert(PidApp_YawRateLoop(0.0f, 10.0f));
    assert(near(s_target_yaw, 0.4f) && pidYawRate.Pout == 10.0f && pidYawRate.out == 40.0f);
    /* 总输出饱和时冻结进一步加深饱和的积分。 */
    s_target_yaw = 0.0f; s_target_yaw_rate = 90.0f;
    s_yaw_rate_gain = (PidAppGain_t) {.kp = 10.0f, .ki = 0.5f, .kf = 1.0f};
    PidApp_YawRateInit();
    assert(PidApp_YawRateLoop(0.0f, 0.0f) && pidYawRate.out == 90.0f && pidYawRate.Iout == 0.0f);
    assert(near(s_target_yaw, 0.9f));
    s_target_yaw = 0.0f; s_target_yaw_rate = -90.0f; PidApp_YawRateReset();
    assert(PidApp_YawRateLoop(0.0f, 0.0f) && pidYawRate.out == -90.0f && pidYawRate.Iout == 0.0f);
    /* 堵转时目标最多领先45°，积分不能继续顶在限幅上累积。 */
    s_yaw_rate_gain = (PidAppGain_t) {.ki = 0.1f, .kf = 1.0f};
    PidApp_YawRateInit(); s_target_yaw = 45.0f; s_target_yaw_rate = 30.0f;
    for (unsigned int i = 0; i < 1000U; i++) { assert(PidApp_YawRateLoop(0.0f, 0.0f)); }
    assert(near(s_target_yaw, 45.0f) && pidYawRate.Iout == 0.0f);
    s_target_yaw = -45.0f; s_target_yaw_rate = -30.0f;
    for (unsigned int i = 0; i < 1000U; i++) { assert(PidApp_YawRateLoop(0.0f, 0.0f)); }
    assert(near(s_target_yaw, -45.0f) && pidYawRate.Iout == 0.0f);
    s_yaw_rate_gain = (PidAppGain_t) {.ki = 1.0f}; PidApp_YawRateInit();
    s_target_yaw = 0.0f; s_target_yaw_rate = 1.0f;
    for (unsigned int i = 0; i < 100U; i++) { assert(PidApp_YawRateLoop(0.0f, 0.0f)); }
    assert(pidYawRate.Iout == 30.0f);
    s_target_yaw_rate = -1.0f;
    assert(PidApp_YawRateLoop(0.0f, 0.0f) && pidYawRate.Iout == 29.0f);
    s_yaw_rate_gain.ki = 0.0f;
    assert(PidApp_YawRateLoop(0.0f, 0.0f) && pidYawRate.Iout == 0.0f);
    /* 满基础速度仍继续生成角度轨迹，由角度环削减实际基础速度给转向让路。 */
    s_yaw_rate_gain = (PidAppGain_t) {.kf = 1.0f}; PidApp_YawRateInit();
    s_base_rpm = 150.0f; s_target_yaw = 20.0f; s_target_yaw_rate = 90.0f;
    assert(PidApp_YawRateLoop(20.0f, 0.0f) && near(s_target_yaw, 20.9f) && pidYawRate.out == 90.0f);
    s_base_rpm = -150.0f; s_target_yaw = -20.0f; s_target_yaw_rate = -90.0f;
    assert(PidApp_YawRateLoop(-20.0f, 0.0f) && near(s_target_yaw, -20.9f) && pidYawRate.out == -90.0f);
    s_base_rpm = 0.0f; s_yaw_rate_gain = (PidAppGain_t) {.kf = 1.0f};
    s_base_rpm = 150.1f; assert(!PidApp_YawRateLoop(0.0f, 0.0f));
    s_base_rpm = -150.1f; assert(!PidApp_YawRateLoop(0.0f, 0.0f));
    s_base_rpm = 0.0f;
    s_target_yaw_rate = 90.01f; assert(!PidApp_YawRateLoop(0.0f, 0.0f));
    s_target_yaw_rate = -90.01f; assert(!PidApp_YawRateLoop(0.0f, 0.0f));
    s_target_yaw_rate = NAN; assert(!PidApp_YawRateLoop(0.0f, 0.0f));
    s_target_yaw_rate = 0.0f;
    assert(!PidApp_YawRateLoop(NAN, 0.0f));
    assert(!PidApp_YawRateLoop(0.0f, INFINITY));
    s_target_yaw = NAN; assert(!PidApp_YawRateLoop(0.0f, 0.0f));
    s_target_yaw = 0.0f;
    s_yaw_rate_gain.kf = NAN; assert(!PidApp_YawRateLoop(0.0f, 0.0f));
    s_yaw_rate_gain = (PidAppGain_t) {.kp = FLT_MAX};
    s_target_yaw_rate = 90.0f;
    assert(!PidApp_YawRateLoop(0.0f, 0.0f) && pidYawRate.out == 0.0f);
    s_target_yaw_rate = 0.0f;
}

static void yaw_rate_tick(float yaw, float rate)
{
    mock_time_ms += 10U;
    set_angle_feedback(yaw);
    app_imu_state.gyro_z_corrected_dps = rate;
    speed_tick(); app_drive_process();
}

static void test_yaw_rate_drive(void)
{
    mock_gpio_pins = 0U; mock_time_ms = 1000U;
    app_imu_state = (app_imu_state_t) {0}; app_imu_calibrate_request = false;
    s_angle_gain = (PidAppAngleGain_t) {.kp = 1.0f}; s_angle_direction = 1.0f;
    s_yaw_rate_gain = (PidAppGain_t) {.kp = 0.5f, .kf = 1.0f};
    s_target_yaw_rate = 30.0f; PidApp_AngleSetTarget(0.0f, 45.0f);
    app_drive_init();
    assert(app_drive_yaw_rate_enable == (APP_DRIVE_YAW_RATE_DEFAULT_ENABLE != 0));
    assert(!app_drive_yaw_rate_active);
    app_drive_yaw_rate_enable = false;
    yaw_rate_tick(12.0f, 10.0f);
    assert(s_target_yaw == 45.0f && left_motor_speed == 33.0f && !app_drive_yaw_rate_active);
    app_drive_yaw_rate_enable = true;
    yaw_rate_tick(12.0f, 10.0f);
    assert(app_drive_yaw_rate_active && near(s_target_yaw, 12.4f));
    assert(near(pidYawRate.out, 40.0f) && near(left_motor_speed, 0.4f));
    yaw_rate_tick(12.0f, 10.0f);
    assert(near(s_target_yaw, 12.8f) && drv_motor_get_pwm(DRV_MOTOR_LEFT) > 0);
    assert(drv_motor_get_pwm(DRV_MOTOR_RIGHT) < 0);
    /* 目标角速度为0且反馈为0后，不再累加，角度环继续保持最后航向。 */
    s_target_yaw_rate = 0.0f; float heading = s_target_yaw;
    yaw_rate_tick(12.0f, 0.0f); assert(near(s_target_yaw, heading));
    app_drive_yaw_rate_enable = false;
    yaw_rate_tick(12.0f, 0.0f);
    assert(!app_drive_yaw_rate_active && pidYawRate.out == 0.0f && near(s_target_yaw, heading));
    s_target_yaw = 20.0f;
    yaw_rate_tick(12.0f, 0.0f); assert(left_motor_speed == 8.0f);
    app_drive_yaw_rate_enable = true; s_target_yaw_rate = -30.0f;
    yaw_rate_tick(12.0f, -10.0f);
    assert(near(s_target_yaw, 11.6f) && near(pidYawRate.out, -40.0f));
    /* 错序/未启用的非零串口命令不得接管；合法零帧清两外环且超时不恢复。 */
    assert(!app_drive_set_serial_twist(1U, 100, 100) && app_drive_yaw_rate_active);
    assert(app_drive_set_serial_twist(1U, 0, 0));
    assert(!app_drive_yaw_rate_enable && !app_drive_yaw_rate_active && pidYawRate.out == 0.0f);
    assert(app_drive_set_serial_twist(2U, 100, 200));
    yaw_rate_tick(12.0f, 0.0f);
    assert(s_base_rpm == 10.0f && s_target_yaw_rate == 2.0f);
    mock_time_ms += 250U; app_drive_process();
    assert(!app_drive_serial_armed && !app_drive_angle_enable && !app_drive_yaw_rate_enable);
    assert(drv_motor_get_pwm(DRV_MOTOR_LEFT) == 0 && drv_motor_get_pwm(DRV_MOTOR_RIGHT) == 0);
    /* 只打开外环开关不能绕过本地模式开关。 */
    app_drive_yaw_rate_enable = true; yaw_rate_tick(12.0f, 0.0f);
    assert(!app_drive_yaw_rate_active && !app_drive_angle_active);
    app_drive_angle_enable = true; yaw_rate_tick(12.0f, 0.0f);
    assert(app_drive_yaw_rate_active);
    mock_time_ms += 31U; app_drive_process();
    assert(!app_drive_angle_enable && !app_drive_yaw_rate_enable && pidYawRate.out == 0.0f);
    app_drive_angle_enable = app_drive_yaw_rate_enable = true;
    yaw_rate_tick(12.0f, 0.0f); app_imu_state.attitude_resets++; app_drive_process();
    assert(!app_drive_yaw_rate_enable && !app_drive_yaw_rate_active);
    app_drive_angle_enable = app_drive_yaw_rate_enable = true;
    yaw_rate_tick(12.0f, 0.0f); app_imu_calibrate_request = true; app_drive_process();
    assert(!app_drive_yaw_rate_enable && !app_drive_yaw_rate_active);
    app_imu_calibrate_request = false;
    app_drive_angle_enable = app_drive_yaw_rate_enable = true;
    yaw_rate_tick(12.0f, 0.0f); speed_tick(); speed_tick(); app_drive_process();
    assert(!app_drive_yaw_rate_enable && !app_drive_angle_enable);
    /* 角速度非有限值及非法参数必须联动锁停，不留下旧PWM或旧积分。 */
    app_drive_angle_enable = app_drive_yaw_rate_enable = true;
    yaw_rate_tick(12.0f, NAN);
    assert(!app_drive_angle_enable && !app_drive_yaw_rate_enable && pidYawRate.out == 0.0f);
    assert(drv_motor_get_pwm(DRV_MOTOR_LEFT) == 0 && drv_motor_get_pwm(DRV_MOTOR_RIGHT) == 0);
    app_drive_angle_enable = app_drive_yaw_rate_enable = true; s_target_yaw_rate = 90.01f;
    yaw_rate_tick(12.0f, 0.0f); assert(!app_drive_yaw_rate_enable && !app_drive_angle_active);
    /* 首次校准和启动积压继续等待，目标航向只在真正切入时对齐。 */
    app_drive_init(); app_drive_yaw_rate_enable = true; s_target_yaw_rate = 30.0f;
    app_imu_state.calibrated = false; s_target_yaw = 45.0f;
    speed_tick(); speed_tick(); app_drive_process();
    assert(app_drive_yaw_rate_enable && !app_drive_yaw_rate_active && s_target_yaw == 45.0f);
    speed_tick(); app_drive_process(); assert(app_drive_yaw_rate_enable && !app_drive_yaw_rate_active);
    yaw_rate_tick(-179.8f, 30.0f);
    assert(app_drive_yaw_rate_active && near(s_target_yaw, -179.5f));
}

static void test_serial_twist_faults(void)
{
    s_angle_gain = (PidAppAngleGain_t) {.kp = 1.0f};
    s_yaw_rate_gain = (PidAppGain_t) {.kf = 1.0f};
    s_angle_direction = 1.0f;
    for (unsigned int fault = 0; fault < 8U; fault++) {
        mock_gpio_pins = 0U; mock_time_ms = 1000U;
        app_imu_state = (app_imu_state_t) {0}; app_imu_calibrate_request = false;
        set_angle_feedback(0.0f); app_drive_init();
        assert(app_drive_set_serial_twist(255U, 0, 0));
        assert(app_drive_set_serial_twist(0U, 300, 9000));
        yaw_rate_tick(0.0f, 0.0f);
        assert(app_drive_serial_armed && app_drive_yaw_rate_active);
        assert(!app_drive_set_serial_twist(0U, 0, 0));
        assert(!app_drive_set_serial_twist(255U, 0, 0));
        assert(!app_drive_set_serial_twist(128U, 0, 0));
        assert(s_base_rpm == 30.0f && s_target_yaw_rate == 90.0f);
        switch (fault) {
            case 0: app_imu_state.data_valid = false; break;
            case 1: app_imu_state.calibrated = false; break;
            case 2: app_imu_state.attitude_resets++; break;
            case 3: app_imu_calibrate_request = true; break;
            case 4: mock_time_ms += 31U; break;
            case 5: app_imu_state.gyro_z_corrected_dps = NAN; break;
            case 6: app_imu_state.gyro_x_corrected_dps = 328.0f; break;
            default: app_imu_state.yaw_deg = NAN; break;
        }
        /* 无新编码器窗口也要立即锁停，恢复反馈不能自动续上旧非零目标。 */
        app_drive_process();
        assert(!app_drive_serial_armed && !app_drive_angle_enable && !app_drive_yaw_rate_enable);
        assert(s_base_rpm == 0.0f && s_target_yaw_rate == 0.0f && pidAngle.out == 0.0f && pidYawRate.out == 0.0f);
        assert(drv_motor_get_pwm(DRV_MOTOR_LEFT) == 0 && drv_motor_get_pwm(DRV_MOTOR_RIGHT) == 0);
        app_imu_state = (app_imu_state_t) {0}; app_imu_calibrate_request = false;
        set_angle_feedback(0.0f);
        assert(!app_drive_set_serial_twist(1U, 300, 9000));
        assert(app_drive_set_serial_twist(1U, 0, 0));
        assert(app_drive_set_serial_twist(2U, 300, 9000));
        yaw_rate_tick(0.0f, 0.0f); assert(app_drive_yaw_rate_active);
    }
    /* 未完成校准时收到非零，也不能留下等校准恢复后自动执行的命令。 */
    app_drive_init(); app_imu_state.calibrated = false;
    assert(app_drive_set_serial_twist(0U, 0, 0));
    assert(!app_drive_set_serial_twist(1U, 300, 0) && !app_drive_serial_armed);
    set_angle_feedback(0.0f); yaw_rate_tick(0.0f, 0.0f);
    assert(left_motor_speed == 0.0f && right_motor_speed == 0.0f);
}

static void serial_bytes(const uint8_t *data, size_t length)
{
    assert(length <= sizeof(mock_serial_input));
    memcpy(mock_serial_input, data, length);
    mock_serial_length = length; mock_serial_offset = 0U;
    do { app_uart_process(); } while (mock_serial_offset < mock_serial_length);
}

static void make_twist_bytes(uint8_t frame[11], uint8_t seq, int16_t linear, int16_t angular)
{
    uint16_t a = (uint16_t) linear, b = (uint16_t) angular;
    const uint8_t body[9] = {0xAA, 0x55, 2, 4, seq, (uint8_t) a, (uint8_t) (a >> 8),
                            (uint8_t) b, (uint8_t) (b >> 8)};
    memcpy(frame, body, sizeof(body));
    uint16_t crc = app_uart_crc16(frame + 2, 7);
    frame[9] = (uint8_t) crc; frame[10] = (uint8_t) (crc >> 8);
}

static void test_serial_decoder_cascade(void)
{
    const uint8_t zero[] = {0xAA,0x55,2,4,0,0,0,0,0,0x8C,0x97};
    const uint8_t forward[] = {0xAA,0x55,2,4,1,0xE8,3,0,0,0xA4,0x65};
    const uint8_t turn[] = {0xAA,0x55,2,4,3,0,0,0x28,0x23,0x10,0xE2};
    const uint8_t old[] = {0xAA,0x55,1,4,1,0x2C,1,0xD4,0xFE,0x21,0x7D};
    s_angle_gain = (PidAppAngleGain_t) {.kp = 1.0f};
    s_yaw_rate_gain = (PidAppGain_t) {.kf = 1.0f}; s_angle_direction = 1.0f;
    for (size_t split = 0; split <= sizeof(zero); split++) {
        mock_gpio_pins = 0U; mock_time_ms = 1000U;
        app_imu_state = (app_imu_state_t) {0}; app_imu_calibrate_request = false;
        set_angle_feedback(0.0f); app_uart_init(); app_drive_init();
        serial_bytes(zero, split);
        assert(app_drive_serial_armed == (split == sizeof(zero)));
        serial_bytes(zero + split, sizeof(zero) - split);
        assert(app_drive_serial_armed && app_orangepi_uart_rx.twist_frames == 1U);
    }
    serial_bytes(old, sizeof(old));
    assert(app_orangepi_uart_rx.twist_frames == 1U && s_base_rpm == 0.0f);
    serial_bytes(forward, sizeof(forward)); yaw_rate_tick(0.0f, 0.0f);
    assert(app_orangepi_uart_rx.last_linear == 1000 && app_orangepi_uart_rx.last_angular == 0);
    assert(left_motor_speed == 100.0f && right_motor_speed == 100.0f);
    serial_bytes(turn, sizeof(turn)); yaw_rate_tick(0.0f, 0.0f); yaw_rate_tick(0.0f, 0.0f);
    assert(near(s_target_yaw, 1.8f));
    uint8_t frame[11]; make_twist_bytes(frame, 4U, 0, 9000);
    serial_bytes(frame, sizeof(frame)); assert(near(s_target_yaw, 1.8f));
    yaw_rate_tick(0.0f, 0.0f); assert(near(s_target_yaw, 2.7f));
    /* 无效CRC、越界、旧序号均不续命，期间反馈不断更新也必须在250ms停车。 */
    uint32_t accepted = app_orangepi_uart_rx.twist_frames;
    make_twist_bytes(frame, 5U, 1501, 0); serial_bytes(frame, sizeof(frame));
    make_twist_bytes(frame, 5U, 0, 9001); serial_bytes(frame, sizeof(frame));
    make_twist_bytes(frame, 4U, 0, 0); serial_bytes(frame, sizeof(frame));
    assert(app_orangepi_uart_rx.twist_frames == accepted);
    make_twist_bytes(frame, 5U, 0, 9000); frame[9] ^= 1U;
    for (unsigned int i = 0; i < 25U; i++) {
        serial_bytes(frame, sizeof(frame)); yaw_rate_tick(0.0f, 0.0f);
    }
    assert(!app_drive_serial_armed && left_motor_speed == 0.0f && right_motor_speed == 0.0f);
    assert(app_orangepi_uart_rx.twist_frames == accepted && app_orangepi_uart_rx.twist_rejected > 0U);
    make_twist_bytes(frame, 6U, 300, 0); serial_bytes(frame, sizeof(frame));
    assert(!app_drive_serial_armed);
    make_twist_bytes(frame, 6U, 0, 0); serial_bytes(frame, sizeof(frame));
    assert(app_drive_serial_armed);
}

int main(void)
{
    test_motor();
    test_encoder();
    test_serial_drive();
    test_angle_pid();
    test_angle_drive();
    test_turn_priority_limits();
    test_yaw_rate_pid();
    test_yaw_rate_drive();
    test_serial_twist_faults();
    test_serial_decoder_cascade();
    puts("PASS: motor and encoder drivers, twist units/cascade, timeout stop and zero-frame rearm");
    puts("PASS: cascaded angle PID/sign/wrap/derivative/limits, IMU gating, serial takeover and fault lock");
    puts("PASS: yaw-rate feedforward/PID/integration/wrap/anti-windup, mode switching and shared fault stop");
    puts("PASS: +/-150RPM wheel/base and +/-90dps rate limits, turn priority across forward/reverse/direction");
    puts("PASS: real 0x02 decoder-to-cascade integration, immediate zero stop, invalid traffic timeout and IMU fault rearm");
    return 0;
}
