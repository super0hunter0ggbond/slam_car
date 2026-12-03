#ifndef APP_IMU_H
#define APP_IMU_H

#include <stdbool.h>
#include <stdint.h>
#include "drv_imu660rc.h"

typedef struct {
    uint8_t id;             /* 最新一次成功读取的设备标识，预期 0x70。 */
    bool read_ok;           /* 最近一次 SPI 传输是否完成。 */
    bool id_ok;             /* 最近一次读取是否为预期设备。 */
    uint32_t read_count;    /* ID读取尝试次数，采样阶段每10ms检查一次。 */
    uint32_t error_count;   /* ID、配置、通信或新数据等待超时次数。 */
    bool configured;       /* 量程和输出率已配置且读回校验通过。 */
    bool data_valid;       /* 数据有效；故障或200ms无新数据时清零。 */
    drv_imu660rc_sample_t raw;
    float acc_x_g, acc_y_g, acc_z_g;             /* 单位g，包含重力。 */
    float gyro_x_dps, gyro_y_dps, gyro_z_dps;   /* 单位°/s，未校准零偏。 */
    uint32_t sample_count;  /* 成功收到完整六轴新数据的次数。 */
    uint32_t last_sample_ms;
    bool calibrated;       /* 连续静止样本校准完成。 */
    uint32_t calibration_count;
    uint32_t calibration_restarts;
    float gyro_bias_x_dps, gyro_bias_y_dps, gyro_bias_z_dps;
    float gyro_x_corrected_dps, gyro_y_corrected_dps, gyro_z_corrected_dps;
    bool attitude_valid;   /* 校准完成且姿态解算已初始化。 */
    float roll_deg, pitch_deg, yaw_deg;
    float quaternion[4];   /* 顺序w,x,y,z。 */
    uint32_t attitude_count;
    uint32_t attitude_resets; /* 超长采样间隔或异常后重建倾角/重置航向。 */
} app_imu_state_t;

extern volatile app_imu_state_t app_imu_state;
/* 在Watch写1请求重新静止校准，处理后自动清0，yaw也重新置0。 */
extern volatile bool app_imu_calibrate_request;
void app_imu_init(void);
void app_imu_process(void);

#endif
