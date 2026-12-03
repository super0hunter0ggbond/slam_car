#ifndef DRV_IMU660RC_H
#define DRV_IMU660RC_H

#include <stdbool.h>
#include <stdint.h>

#define DRV_IMU660RC_EXPECTED_ID 0x70U

typedef struct {
    int16_t acc_x, acc_y, acc_z;
    int16_t gyro_x, gyro_y, gyro_z;
} drv_imu660rc_sample_t;

typedef enum {
    DRV_IMU660RC_ERROR,
    DRV_IMU660RC_NOT_READY,
    DRV_IMU660RC_SAMPLE_READY
} drv_imu660rc_result_t;

/* 系统外设配置完成后调用，释放片选。 */
void drv_imu660rc_init(void);
/* 返回总线读取是否完成；设备型号需另外比较 EXPECTED_ID。失败不修改输出。 */
bool drv_imu660rc_read_id(uint8_t *id);
/* 发起全局复位，调用方须等待至少30ms后再配置。 */
bool drv_imu660rc_reset(void);
/* 配置并读回校验：±8g、±2000°/s，两路120Hz，BDU和地址递增。 */
bool drv_imu660rc_configure(void);
/* 两路均有新数据时一次连续读取12字节，失败或未就绪均不修改输出。 */
drv_imu660rc_result_t drv_imu660rc_read_sample(drv_imu660rc_sample_t *sample);

#endif
