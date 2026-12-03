#include "app_drive.h"
#include "app_imu.h"
#include "pid_app.h"
#include "drv_encoder.h"
#include "drv_motor.h"
#include "drv_rgb.h"
#include "drv_time.h"
#include <math.h>

/* 临时最小化右轮驱动链路排查测试：脱离PID/遥控/编码器反馈，每个10ms采样窗口
 * 都在+PWM和-PWM之间翻转符号后重新下发，复现PID震荡穿零时cc0/cc1互换极值的
 * 写寄存器节奏，用于判断10秒失控是否和"符号翻转瞬间的两次独立寄存器写入"
 * 这个动作本身有关；验证完必须改回0。
 * 绿灯=测试运行中，蓝灯=已持续超过APP_DRIVE_RAW_TEST_SURVIVE_MS仍在指令输出。 */
#ifndef APP_DRIVE_RAW_RIGHT_TEST
#define APP_DRIVE_RAW_RIGHT_TEST 0
#endif
#define APP_DRIVE_RAW_RIGHT_TEST_PWM 300
#define APP_DRIVE_RAW_TEST_SURVIVE_MS 12000U

#define APP_DRIVE_SERIAL_TIMEOUT_MS 250U
#define APP_DRIVE_SERIAL_MAX_LINEAR 1500
#define APP_DRIVE_SERIAL_MAX_ANGULAR 9000
#define APP_DRIVE_ANGLE_MAX_AGE_MS 30U
#ifndef APP_DRIVE_ANGLE_DEFAULT_ENABLE
#define APP_DRIVE_ANGLE_DEFAULT_ENABLE 1
#endif
/* 默认仍运行原角度闭环；改为1可在IMU校准完成后启用角速度外环。 */
#ifndef APP_DRIVE_YAW_RATE_DEFAULT_ENABLE
#define APP_DRIVE_YAW_RATE_DEFAULT_ENABLE 1
#endif

volatile bool app_drive_serial_armed;
volatile bool app_drive_angle_enable = APP_DRIVE_ANGLE_DEFAULT_ENABLE;
volatile bool app_drive_angle_active;
volatile bool app_drive_yaw_rate_enable = APP_DRIVE_YAW_RATE_DEFAULT_ENABLE;
volatile bool app_drive_yaw_rate_active;
volatile uint32_t app_drive_startup_overruns;
static bool app_drive_angle_started;
static uint32_t app_drive_angle_attitude_resets;
static uint32_t app_drive_serial_last_ms;
static uint8_t app_drive_serial_sequence;
static int16_t app_drive_serial_linear;
static int16_t app_drive_serial_angular;

static void app_drive_cancel_angle(bool lock)
{
    if (lock) {
        app_drive_angle_enable = false;
        app_drive_yaw_rate_enable = false;
    }
    app_drive_angle_active = false;
    app_drive_yaw_rate_active = false;
    PidApp_YawRateReset();
    PidApp_AngleReset();
    PidApp_SpeedStop();
}

static bool app_drive_angle_feedback_valid(void)
{
    return !app_imu_calibrate_request && app_imu_state.id_ok &&
           app_imu_state.configured && app_imu_state.data_valid &&
           app_imu_state.calibrated && app_imu_state.attitude_valid &&
           (uint32_t) (drv_time_ms() - app_imu_state.last_sample_ms) <= APP_DRIVE_ANGLE_MAX_AGE_MS;
}

static bool app_drive_serial_feedback_valid(void)
{
    /* 与上行gz同源，但直接使用未量化的校正角速度；任何轴超出遥测i16范围即停车。 */
    float x = app_imu_state.gyro_x_corrected_dps;
    float y = app_imu_state.gyro_y_corrected_dps;
    float z = app_imu_state.gyro_z_corrected_dps;
    return app_drive_angle_feedback_valid() && isfinite(app_imu_state.yaw_deg) &&
           isfinite(x) && isfinite(y) && isfinite(z) &&
           x >= -327.68f && x <= 327.67f &&
           y >= -327.68f && y <= 327.67f &&
           z >= -327.68f && z <= 327.67f;
}

static void app_drive_cancel_serial(void)
{
    if (app_drive_serial_armed) {
        app_drive_serial_armed = false;
        app_drive_serial_linear = 0;
        app_drive_serial_angular = 0;
        PidApp_AngleSetTarget(0.0f, 0.0f);
        s_target_yaw_rate = 0.0f;
        app_drive_cancel_angle(true);
    }
}

static bool app_drive_serial_expired(uint32_t now)
{
    return (uint32_t) (now - app_drive_serial_last_ms) >= APP_DRIVE_SERIAL_TIMEOUT_MS;
}

bool app_drive_set_serial_twist(uint8_t sequence, int16_t linear, int16_t angular)
{
    uint32_t now = drv_time_ms();
    if (app_drive_serial_armed && app_drive_serial_expired(now)) {
        app_drive_cancel_serial();
    }
    if (APP_DRIVE_RAW_RIGHT_TEST ||
        linear < -APP_DRIVE_SERIAL_MAX_LINEAR || linear > APP_DRIVE_SERIAL_MAX_LINEAR ||
        angular < -APP_DRIVE_SERIAL_MAX_ANGULAR || angular > APP_DRIVE_SERIAL_MAX_ANGULAR) {
        return false;
    }
    if (app_drive_serial_armed) {
        uint8_t step = (uint8_t) (sequence - app_drive_serial_sequence);
        if (step == 0U || step >= 128U) {
            return false;
        }
    } else {
        if (linear != 0 || angular != 0) {
            return false;
        }
    }

    if (linear == 0 && angular == 0) {
        /* 停车帧不依赖IMU；必须在接收时立即消除旧航向纠偏和所有PID输出。 */
        PidApp_AngleSetTarget(0.0f, 0.0f);
        s_target_yaw_rate = 0.0f;
        app_drive_cancel_angle(true);
    } else {
        if (!app_drive_serial_feedback_valid() ||
            (app_drive_angle_active &&
             app_drive_angle_attitude_resets != app_imu_state.attitude_resets)) {
            app_drive_cancel_serial();
            return false;
        }
        s_base_rpm = linear / 10.0f;
        s_target_yaw_rate = angular / 100.0f;
        app_drive_yaw_rate_enable = true;
    }
    app_drive_serial_linear = linear;
    app_drive_serial_angular = angular;
    app_drive_serial_sequence = sequence;
    app_drive_serial_last_ms = now;
    app_drive_serial_armed = true;
    /* 串口拥有控制权，关闭本地调试回退；非零续帧保留航向轨迹和积分。 */
    app_drive_angle_enable = false;
    return true;
}

#if APP_DRIVE_RAW_RIGHT_TEST
static uint32_t app_drive_raw_test_start_ms;
static bool app_drive_raw_test_survived;
static bool app_drive_raw_test_sign;
#endif

void app_drive_init(void)
{
    drv_motor_init();
    drv_encoder_init();
    PidApp_SpeedInit();
    PidApp_AngleInit();
    PidApp_YawRateInit();
    app_drive_serial_armed = false;
    app_drive_serial_linear = 0;
    app_drive_serial_angular = 0;
    app_drive_angle_enable = APP_DRIVE_ANGLE_DEFAULT_ENABLE;
    app_drive_angle_active = false;
    app_drive_yaw_rate_enable = APP_DRIVE_YAW_RATE_DEFAULT_ENABLE;
    app_drive_yaw_rate_active = false;
    app_drive_angle_started = false;
    app_drive_startup_overruns = 0U;
    drv_encoder_start_periodic();
#if APP_DRIVE_RAW_RIGHT_TEST
    app_drive_raw_test_start_ms = drv_time_ms();
    app_drive_raw_test_survived = false;
    drv_rgb_set(false, true, false);
#endif
}

/* 仅在本地控制有效时调用，顺序固定为角速度环、角度环，随后才更新轮速环。 */
static bool app_drive_update_angle(void)
{
    if (app_drive_yaw_rate_enable) {
        if (!app_drive_yaw_rate_active) {
            /* 首次切入从当前航向起步，丢弃旧角度目标及两外环的历史误差。 */
            PidApp_YawRateReset();
            PidApp_AngleReset();
            PidApp_AngleSetTarget(s_base_rpm, app_imu_state.yaw_deg);
        }
        if (!PidApp_YawRateLoop(app_imu_state.yaw_deg, app_imu_state.gyro_z_corrected_dps)) {
            return false;
        }
    } else if (app_drive_yaw_rate_active) {
        /* 退出后由角度环保持最后累加的航向；用户可再手改s_target_yaw。 */
        PidApp_YawRateReset();
        PidApp_AngleReset();
    }
    if (!PidApp_AngleLoop(app_imu_state.yaw_deg)) { return false; }
    app_drive_yaw_rate_active = app_drive_yaw_rate_enable;
    return true;
}

static void app_drive_update_serial(void)
{
    if (app_drive_serial_linear == 0 && app_drive_serial_angular == 0) {
        PidApp_AngleSetTarget(0.0f, 0.0f);
        s_target_yaw_rate = 0.0f;
        app_drive_cancel_angle(true);
        return;
    }
    if (!app_drive_serial_feedback_valid()) {
        app_drive_cancel_serial();
        return;
    }
    s_base_rpm = app_drive_serial_linear / 10.0f;
    s_target_yaw_rate = app_drive_serial_angular / 100.0f;
    app_drive_angle_enable = false;
    app_drive_yaw_rate_enable = true;
    if (!app_drive_update_angle()) {
        app_drive_cancel_serial();
        return;
    }
    app_drive_angle_attitude_resets = app_imu_state.attitude_resets;
    app_drive_angle_active = true;
    app_drive_angle_started = true;
    PidApp_SpeedUpdate();
}

void app_drive_process(void)
{
    uint32_t periods = drv_encoder_poll_periodic();
#if APP_DRIVE_RAW_RIGHT_TEST
    if (periods >= 1U) {
        /* 每个采样窗口都翻转符号后重新下发，专门复现cc0/cc1互换极值的写入节奏。 */
        int16_t pwm = app_drive_raw_test_sign ? APP_DRIVE_RAW_RIGHT_TEST_PWM : (int16_t) -APP_DRIVE_RAW_RIGHT_TEST_PWM;
        app_drive_raw_test_sign = !app_drive_raw_test_sign;
        (void) drv_motor_set_pair(0, pwm);
    }
    if (!app_drive_raw_test_survived &&
        (uint32_t) (drv_time_ms() - app_drive_raw_test_start_ms) >= APP_DRIVE_RAW_TEST_SURVIVE_MS) {
        app_drive_raw_test_survived = true;
        drv_rgb_set(false, false, true);
    }
    return;
#endif
    if (app_drive_serial_armed && app_drive_serial_expired(drv_time_ms())) {
        app_drive_cancel_serial();
    }
    if (app_drive_angle_active && ((!app_drive_serial_armed && !app_drive_angle_enable) ||
        !(app_drive_serial_armed ? app_drive_serial_feedback_valid() : app_drive_angle_feedback_valid()) ||
        app_drive_angle_attitude_resets != app_imu_state.attitude_resets)) {
        /* 姿态丢失/重建时锁定，防止yaw归零后直接沿用旧目标。 */
        if (app_drive_serial_armed) { app_drive_cancel_serial(); }
        else { app_drive_cancel_angle(true); }
    }
    if (periods == 1U) {
        if (app_drive_serial_armed) {
            app_drive_update_serial();
        } else if (app_drive_angle_enable) {
            if (app_drive_angle_feedback_valid()) {
                if (app_drive_update_angle()) {
                    app_drive_angle_attitude_resets = app_imu_state.attitude_resets;
                    app_drive_angle_active = true;
                    app_drive_angle_started = true;
                    PidApp_SpeedUpdate();
                } else {
                    app_drive_cancel_angle(true);
                }
            } else {
                /* 初次上电先等静止校准完成，等待期间保持零输出。 */
                app_drive_cancel_angle(false);
            }
        } else {
            app_drive_cancel_angle(false);
        }
    } else if (periods > 1U) {
        /* 多个窗口合并时保留计数，跳过本次离散 PID 并停止输出。 */
        bool waiting_startup = app_drive_angle_enable && !app_drive_angle_started &&
                               !app_drive_serial_armed;
        app_drive_cancel_serial();
        /* 首次真正运行前的校准/初始化积压只继续等待，不撤销上电使能。
         * 已经运行过或串口控制期间发生积压，仍执行原锁停保护。 */
        if (waiting_startup) { app_drive_startup_overruns++; }
        app_drive_cancel_angle(!waiting_startup);
    }
}
