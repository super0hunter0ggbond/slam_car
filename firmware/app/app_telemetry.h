#ifndef APP_TELEMETRY_H
#define APP_TELEMETRY_H

#include <stdbool.h>
#include <stdint.h>

#define APP_TELEMETRY_TYPE 0x81U
#define APP_TELEMETRY_PAYLOAD_SIZE 29U
#define APP_TELEMETRY_FRAME_SIZE 36U
#define APP_TELEMETRY_ENC_VALID (1U << 0)
#define APP_TELEMETRY_ENC_NEW   (1U << 1)
#define APP_TELEMETRY_IMU_VALID (1U << 2)
#define APP_TELEMETRY_IMU_NEW   (1U << 3)
#define APP_TELEMETRY_CALIBRATED (1U << 4)
#define APP_TELEMETRY_ATTITUDE_VALID (1U << 5)
#define APP_TELEMETRY_ENC_OVERRUN (1U << 6)
#define APP_TELEMETRY_GYRO_CLIPPED (1U << 7)

typedef struct {
    uint32_t frames_sent;       /* 成功入发送队列，不代表对端已收到。 */
    uint32_t frames_dropped;    /* 整帧队列空间不足。 */
    uint32_t slots_skipped;     /* 主循环迟到而跳过的10ms时隙，不补发。 */
    uint32_t last_t_ms;
    uint8_t last_sequence;
    uint8_t last_flags;
} app_telemetry_state_t;

extern volatile bool app_telemetry_enabled;
extern volatile app_telemetry_state_t app_telemetry_state;
void app_telemetry_init(void);
/* 主循环在编码器与IMU处理后调用，每10ms尝试发送一帧。 */
void app_telemetry_process(void);

#endif
