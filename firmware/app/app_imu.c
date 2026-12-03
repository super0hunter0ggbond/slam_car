#include "app_imu.h"
#include "drv_time.h"
#include "mahony.h"
#include <math.h>

#define APP_IMU_STARTUP_MS 50U
#define APP_IMU_RESET_MS 30U
#define APP_IMU_SETTLE_MS 100U
#define APP_IMU_RETRY_MS 500U
#define APP_IMU_SAMPLE_MS 10U
#define APP_IMU_FRESH_TIMEOUT_MS 200U
/* 100Hz下连续200个静止样本约2秒；单次超过30ms则重新积累。 */
#define APP_IMU_CALIBRATION_SAMPLES 200U
#define APP_IMU_CALIBRATION_GAP_MS 30U
#define APP_IMU_STILL_GYRO_DPS 3.0f
#define APP_IMU_STILL_GYRO_VARIANCE 0.0625f
#define APP_IMU_STILL_ACC_DELTA2 0.0009f
#define APP_IMU_MAHONY_KP 2.0f
#define APP_IMU_ATTITUDE_MAX_GAP_MS 50U

typedef enum {
    APP_IMU_PROBE,
    APP_IMU_WAIT_RESET,
    APP_IMU_WAIT_SETTLE,
    APP_IMU_SAMPLING
} app_imu_stage_t;

volatile app_imu_state_t app_imu_state;
static app_imu_stage_t app_imu_stage;
static uint32_t app_imu_last_ms;
static uint32_t app_imu_interval_ms;
static uint32_t app_imu_fresh_ms;
volatile bool app_imu_calibrate_request;
static mahony_t app_imu_filter;
static float app_imu_gyro_mean[3], app_imu_gyro_m2[3];
static float app_imu_acc_mean[3], app_imu_acc_reference[3];
static uint32_t app_imu_calibration_last_ms, app_imu_attitude_last_ms;

static void app_imu_reset_calibration(void)
{
    app_imu_state.calibrated = false;
    app_imu_state.attitude_valid = false;
    app_imu_state.calibration_count = 0U;
    app_imu_state.gyro_bias_x_dps = 0.0f;
    app_imu_state.gyro_bias_y_dps = 0.0f;
    app_imu_state.gyro_bias_z_dps = 0.0f;
    for (unsigned int i = 0; i < 3U; i++) {
        app_imu_gyro_mean[i] = app_imu_gyro_m2[i] = app_imu_acc_mean[i] = 0.0f;
    }
}

void app_imu_init(void)
{
    drv_imu660rc_init();
    app_imu_state = (app_imu_state_t) {0};
    app_imu_stage = APP_IMU_PROBE;
    app_imu_last_ms = drv_time_ms();
    app_imu_interval_ms = APP_IMU_STARTUP_MS;
    app_imu_calibrate_request = false;
    app_imu_reset_calibration();
}

static void app_imu_retry(uint32_t now)
{
    app_imu_state.data_valid = false;
    app_imu_state.configured = false;
    app_imu_state.error_count++;
    app_imu_reset_calibration();
    app_imu_stage = APP_IMU_PROBE;
    app_imu_last_ms = now;
    app_imu_interval_ms = APP_IMU_RETRY_MS;
}

static bool app_imu_check_id(void)
{
    uint8_t id;
    bool ok = drv_imu660rc_read_id(&id);
    if (ok) { app_imu_state.id = id; }
    app_imu_state.read_ok = ok;
    app_imu_state.id_ok = ok && id == DRV_IMU660RC_EXPECTED_ID;
    app_imu_state.read_count++;
    return app_imu_state.id_ok;
}

static void app_imu_save_attitude(uint32_t now)
{
    float roll, pitch, yaw;
    mahony_euler(&app_imu_filter, &roll, &pitch, &yaw);
    app_imu_state.roll_deg = roll;
    app_imu_state.pitch_deg = pitch;
    app_imu_state.yaw_deg = yaw;
    for (unsigned int i = 0; i < 4U; i++) {
        app_imu_state.quaternion[i] = app_imu_filter.q[i];
    }
    app_imu_state.attitude_valid = true;
    app_imu_state.attitude_count++;
    app_imu_attitude_last_ms = now;
}

static bool app_imu_calibrate(const float acc[3], const float gyro[3], uint32_t now)
{
    uint32_t count = app_imu_state.calibration_count;
    float norm2 = 0.0f, delta2 = 0.0f;
    bool still = true;
    for (unsigned int i = 0; i < 3U; i++) {
        norm2 += acc[i] * acc[i];
        float delta = acc[i] - app_imu_acc_reference[i];
        if (count != 0U) { delta2 += delta * delta; }
        if (fabsf(gyro[i]) > APP_IMU_STILL_GYRO_DPS) { still = false; }
    }
    still = still && norm2 >= 0.81f && norm2 <= 1.21f &&
            delta2 <= APP_IMU_STILL_ACC_DELTA2;
    if (!still || (count != 0U &&
        (uint32_t) (now - app_imu_calibration_last_ms) > APP_IMU_CALIBRATION_GAP_MS)) {
        app_imu_reset_calibration();
        app_imu_state.calibration_restarts++;
        return false;
    }
    count++;
    for (unsigned int i = 0; i < 3U; i++) {
        if (count == 1U) { app_imu_acc_reference[i] = acc[i]; }
        float delta = gyro[i] - app_imu_gyro_mean[i];
        app_imu_gyro_mean[i] += delta / (float) count;
        app_imu_gyro_m2[i] += delta * (gyro[i] - app_imu_gyro_mean[i]);
        app_imu_acc_mean[i] += (acc[i] - app_imu_acc_mean[i]) / (float) count;
    }
    app_imu_calibration_last_ms = now;
    app_imu_state.calibration_count = count;
    if (count < APP_IMU_CALIBRATION_SAMPLES) { return false; }
    for (unsigned int i = 0; i < 3U; i++) {
        if (app_imu_gyro_m2[i] / (float) (count - 1U) > APP_IMU_STILL_GYRO_VARIANCE) {
            app_imu_reset_calibration();
            app_imu_state.calibration_restarts++;
            return false;
        }
    }
    if (!mahony_init(&app_imu_filter, app_imu_acc_mean[0],
                     app_imu_acc_mean[1], app_imu_acc_mean[2])) { return false; }
    app_imu_state.gyro_bias_x_dps = app_imu_gyro_mean[0];
    app_imu_state.gyro_bias_y_dps = app_imu_gyro_mean[1];
    app_imu_state.gyro_bias_z_dps = app_imu_gyro_mean[2];
    app_imu_state.calibrated = true;
    app_imu_save_attitude(now);
    return true;
}

static void app_imu_update_attitude(const float acc[3], const float gyro[3], uint32_t now)
{
    bool just_calibrated = false;
    if (!app_imu_state.calibrated) {
        just_calibrated = app_imu_calibrate(acc, gyro, now);
        if (!just_calibrated) { return; }
    }
    float gx = gyro[0] - app_imu_state.gyro_bias_x_dps;
    float gy = gyro[1] - app_imu_state.gyro_bias_y_dps;
    float gz = gyro[2] - app_imu_state.gyro_bias_z_dps;
    app_imu_state.gyro_x_corrected_dps = gx;
    app_imu_state.gyro_y_corrected_dps = gy;
    app_imu_state.gyro_z_corrected_dps = gz;
    if (just_calibrated) { return; }
    if (!app_imu_state.attitude_valid) {
        float a2 = acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2];
        if (a2 >= 0.64f && a2 <= 1.44f &&
            mahony_init(&app_imu_filter, acc[0], acc[1], acc[2])) {
            app_imu_save_attitude(now);
        }
        return;
    }
    uint32_t elapsed = (uint32_t) (now - app_imu_attitude_last_ms);
    if (elapsed > APP_IMU_ATTITUDE_MAX_GAP_MS ||
        !mahony_update(&app_imu_filter, gx, gy, gz, acc[0], acc[1], acc[2],
                       (float) elapsed * 0.001f, APP_IMU_MAHONY_KP)) {
        app_imu_state.attitude_valid = false;
        app_imu_state.attitude_resets++;
        return;
    }
    app_imu_save_attitude(now);
}

static void app_imu_publish(const drv_imu660rc_sample_t *sample, uint32_t now)
{
    app_imu_state.raw = *sample;
    /* ST数据手册：±8g为0.244mg/LSB，±2000°/s为70mdps/LSB。 */
    app_imu_state.acc_x_g = sample->acc_x * 0.000244f;
    app_imu_state.acc_y_g = sample->acc_y * 0.000244f;
    app_imu_state.acc_z_g = sample->acc_z * 0.000244f;
    app_imu_state.gyro_x_dps = sample->gyro_x * 0.07f;
    app_imu_state.gyro_y_dps = sample->gyro_y * 0.07f;
    app_imu_state.gyro_z_dps = sample->gyro_z * 0.07f;
    app_imu_state.last_sample_ms = now;
    app_imu_state.sample_count++;
    app_imu_state.data_valid = true;
    app_imu_fresh_ms = now;
    const float acc[3] = {app_imu_state.acc_x_g, app_imu_state.acc_y_g, app_imu_state.acc_z_g};
    const float gyro[3] = {app_imu_state.gyro_x_dps, app_imu_state.gyro_y_dps, app_imu_state.gyro_z_dps};
    app_imu_update_attitude(acc, gyro, now);
}

void app_imu_process(void)
{
    if (app_imu_calibrate_request) {
        app_imu_calibrate_request = false;
        app_imu_reset_calibration();
    }
    uint32_t now = drv_time_ms();
    if ((uint32_t) (now - app_imu_last_ms) < app_imu_interval_ms) { return; }
    app_imu_last_ms = now;

    switch (app_imu_stage) {
    case APP_IMU_PROBE:
        if (!app_imu_check_id()) { app_imu_retry(now); return; }
        app_imu_state.read_ok = drv_imu660rc_reset();
        if (!app_imu_state.read_ok) { app_imu_retry(now); return; }
        app_imu_stage = APP_IMU_WAIT_RESET;
        app_imu_interval_ms = APP_IMU_RESET_MS;
        break;
    case APP_IMU_WAIT_RESET:
        if (!app_imu_check_id()) { app_imu_retry(now); return; }
        app_imu_state.read_ok = drv_imu660rc_configure();
        if (!app_imu_state.read_ok) { app_imu_retry(now); return; }
        app_imu_state.configured = true;
        app_imu_stage = APP_IMU_WAIT_SETTLE;
        app_imu_interval_ms = APP_IMU_SETTLE_MS;
        break;
    case APP_IMU_WAIT_SETTLE:
        app_imu_stage = APP_IMU_SAMPLING;
        app_imu_interval_ms = APP_IMU_SAMPLE_MS;
        app_imu_fresh_ms = now;
        break;
    case APP_IMU_SAMPLING: {
        /* 失接时SPI仍可能读到全FF，每轮确认ID，避免发布假数据。 */
        if (!app_imu_check_id()) { app_imu_retry(now); return; }
        drv_imu660rc_sample_t sample;
        drv_imu660rc_result_t result = drv_imu660rc_read_sample(&sample);
        app_imu_state.read_ok = result != DRV_IMU660RC_ERROR;
        if (result == DRV_IMU660RC_ERROR) { app_imu_retry(now); return; }
        if (result == DRV_IMU660RC_SAMPLE_READY) {
            app_imu_publish(&sample, now);
        } else if ((uint32_t) (now - app_imu_fresh_ms) >= APP_IMU_FRESH_TIMEOUT_MS) {
            app_imu_retry(now);
        }
        break;
    }
    }
}
