#include "app_telemetry.h"
#include "app_uart.h"
#include "app_imu.h"
#include "drv_encoder.h"
#include "drv_time.h"
#include <math.h>

#define APP_TELEMETRY_PERIOD_MS 10U
#define APP_TELEMETRY_MAX_AGE_MS 30U

volatile bool app_telemetry_enabled;
volatile app_telemetry_state_t app_telemetry_state;
static uint32_t app_telemetry_last_ms;
static uint32_t app_telemetry_last_enc_id, app_telemetry_last_imu_id;
static uint8_t app_telemetry_sequence;

static void telemetry_u16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t) value;
    data[1] = (uint8_t) (value >> 8);
}

static void telemetry_u32(uint8_t *data, uint32_t value)
{
    for (unsigned int i = 0; i < 4U; i++) { data[i] = (uint8_t) (value >> (8U * i)); }
}

static uint16_t telemetry_age(bool exists, uint32_t now, uint32_t then)
{
    uint32_t age = (uint32_t) (now - then);
    return !exists || age >= UINT16_MAX ? UINT16_MAX : (uint16_t) age;
}

static int16_t telemetry_gyro(float dps, uint8_t *flags)
{
    float scaled = dps * 100.0f;
    if (!isfinite(scaled)) { *flags |= APP_TELEMETRY_GYRO_CLIPPED; return 0; }
    if (scaled > 32767.0f) { *flags |= APP_TELEMETRY_GYRO_CLIPPED; return INT16_MAX; }
    if (scaled < -32768.0f) { *flags |= APP_TELEMETRY_GYRO_CLIPPED; return INT16_MIN; }
    /* 就近舍入，半单位向远离零的方向。端点附近防止舍入越界。 */
    if (scaled >= 32766.5f) { return INT16_MAX; }
    if (scaled <= -32767.5f) { return INT16_MIN; }
    return (int16_t) (scaled >= 0.0f ? scaled + 0.5f : scaled - 0.5f);
}

void app_telemetry_init(void)
{
    app_telemetry_state = (app_telemetry_state_t) {0};
    app_telemetry_last_ms = drv_time_ms();
    app_telemetry_last_enc_id = app_telemetry_last_imu_id = 0U;
    app_telemetry_sequence = 0U;
    app_telemetry_enabled = true;
}

void app_telemetry_process(void)
{
    uint32_t now = drv_time_ms();
    if (!app_telemetry_enabled) { app_telemetry_last_ms = now; return; }
    uint32_t slots = (uint32_t) (now - app_telemetry_last_ms) / APP_TELEMETRY_PERIOD_MS;
    if (slots == 0U) { return; }
    app_telemetry_last_ms += slots * APP_TELEMETRY_PERIOD_MS;
    app_telemetry_state.slots_skipped += slots - 1U;
    app_telemetry_sequence = (uint8_t) (app_telemetry_sequence + slots - 1U);
    uint8_t sequence = app_telemetry_sequence++;

    /* 数据均由同一主循环更新，只复制已有快照，绝不触发第二次编码器采样。 */
    drv_encoder_snapshot_t enc = {0};
    (void) drv_encoder_get_snapshot(&enc);
    app_imu_state_t imu = app_imu_state;
    uint16_t enc_age = telemetry_age(enc.valid, now, enc.t_ms);
    uint16_t imu_age = telemetry_age(imu.sample_count != 0U, now, imu.last_sample_ms);
    uint8_t flags = 0U;
    bool enc_valid = enc.valid && enc_age <= APP_TELEMETRY_MAX_AGE_MS;
    bool imu_valid = imu.configured && imu.data_valid && imu.id_ok &&
                     imu.sample_count != 0U && imu_age <= APP_TELEMETRY_MAX_AGE_MS;
    if (enc_valid) { flags |= APP_TELEMETRY_ENC_VALID; }
    if (enc_valid && enc.sample_id != app_telemetry_last_enc_id) { flags |= APP_TELEMETRY_ENC_NEW; }
    if (imu_valid) { flags |= APP_TELEMETRY_IMU_VALID; }
    if (imu_valid && imu.sample_count != app_telemetry_last_imu_id) { flags |= APP_TELEMETRY_IMU_NEW; }
    if (imu_valid && imu.calibrated) { flags |= APP_TELEMETRY_CALIBRATED; }
    if (imu_valid && imu.attitude_valid) { flags |= APP_TELEMETRY_ATTITUDE_VALID; }
    if (enc.valid && enc.periods > 1U) { flags |= APP_TELEMETRY_ENC_OVERRUN; }

    int16_t gx = telemetry_gyro(imu.calibrated ? imu.gyro_x_corrected_dps : imu.gyro_x_dps, &flags);
    int16_t gy = telemetry_gyro(imu.calibrated ? imu.gyro_y_corrected_dps : imu.gyro_y_dps, &flags);
    int16_t gz = telemetry_gyro(imu.calibrated ? imu.gyro_z_corrected_dps : imu.gyro_z_dps, &flags);
    uint8_t frame[APP_TELEMETRY_FRAME_SIZE] = {0xAAU, 0x55U, APP_TELEMETRY_TYPE,
                                               APP_TELEMETRY_PAYLOAD_SIZE, sequence, flags};
    telemetry_u32(frame + 6, now);
    /* 新车头左轮=原RIGHT通道，新车头右轮=原LEFT通道，与下行控轮一致。 */
    telemetry_u32(frame + 10, (uint32_t) enc.channel[DRV_ENCODER_RIGHT].total_count);
    telemetry_u32(frame + 14, (uint32_t) enc.channel[DRV_ENCODER_LEFT].total_count);
    telemetry_u16(frame + 18, (uint16_t) gx);
    telemetry_u16(frame + 20, (uint16_t) gy);
    telemetry_u16(frame + 22, (uint16_t) gz);
    telemetry_u16(frame + 24, (uint16_t) imu.raw.acc_x);
    telemetry_u16(frame + 26, (uint16_t) imu.raw.acc_y);
    telemetry_u16(frame + 28, (uint16_t) imu.raw.acc_z);
    telemetry_u16(frame + 30, enc_age);
    telemetry_u16(frame + 32, imu_age);
    telemetry_u16(frame + 34, app_uart_crc16(frame + 2, 32U));

    app_telemetry_state.last_t_ms = now;
    app_telemetry_state.last_sequence = sequence;
    app_telemetry_state.last_flags = flags;
    if (drv_uart_write_frame(DRV_UART_ORANGEPI_BRIDGE, frame, sizeof(frame))) {
        app_telemetry_state.frames_sent++;
        app_telemetry_last_enc_id = enc.sample_id;
        app_telemetry_last_imu_id = imu.sample_count;
    } else {
        app_telemetry_state.frames_dropped++;
    }
}
