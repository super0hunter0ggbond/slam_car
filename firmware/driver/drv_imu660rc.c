/* 寄存器地址、读标志及预期 ID 依据逐飞 zf_device_imu660rc.c/h。
 * 原始数据配置和灵敏度同时核对 ST LSM6DSV16X DS13510 Rev4。
 * SPI 接口适配为 TI MSPM0 DriverLib。 */
#include "drv_imu660rc.h"
#include "ti_msp_dl_config.h"
#include <stddef.h>

#define IMU660RC_WHO_AM_I 0x0FU
#define IMU660RC_SPI_READ 0x80U
#define IMU660RC_FUNC_CFG_ACCESS 0x01U
#define IMU660RC_STATUS_REG 0x1EU
#define IMU660RC_OUTX_L_G 0x22U
/* 有界等待，避免外设异常卡死串口和速度环；不关闭中断。 */
#define IMU660RC_WAIT_LIMIT 2048U

void drv_imu660rc_init(void)
{
    DL_GPIO_setPins(GPIO_IMU_PORT, GPIO_IMU_CS_PIN);
}

static bool imu660rc_transfer(uint8_t tx, uint8_t *rx)
{
    uint32_t remaining = IMU660RC_WAIT_LIMIT;
    while (DL_SPI_isTXFIFOFull(IMU_SPI_INST)) {
        if (--remaining == 0U) { return false; }
    }
    DL_SPI_transmitData8(IMU_SPI_INST, tx);
    remaining = IMU660RC_WAIT_LIMIT;
    while (DL_SPI_isRXFIFOEmpty(IMU_SPI_INST)) {
        if (--remaining == 0U) { return false; }
    }
    *rx = DL_SPI_receiveData8(IMU_SPI_INST);
    return true;
}

static bool imu660rc_access(uint8_t reg, uint8_t *data, size_t length, bool read)
{
    if (data == NULL || length == 0U) { return false; }
    /* 清掉前次异常留下的接收内容，同样限制循环次数。 */
    uint32_t remaining = IMU660RC_WAIT_LIMIT;
    while (!DL_SPI_isRXFIFOEmpty(IMU_SPI_INST)) {
        (void) DL_SPI_receiveData8(IMU_SPI_INST);
        if (--remaining == 0U) { return false; }
    }

    uint8_t ignored;
    DL_GPIO_clearPins(GPIO_IMU_PORT, GPIO_IMU_CS_PIN);
    uint8_t command = read ? (uint8_t) (reg | IMU660RC_SPI_READ) : reg;
    bool ok = imu660rc_transfer(command, &ignored);
    for (size_t i = 0; ok && i < length; i++) {
        uint8_t value;
        ok = imu660rc_transfer(read ? 0x00U : data[i], &value);
        if (ok && read) { data[i] = value; }
    }
    remaining = IMU660RC_WAIT_LIMIT;
    while (ok && DL_SPI_isBusy(IMU_SPI_INST)) {
        if (--remaining == 0U) { ok = false; }
    }
    /* 成功与超时都释放片选。 */
    DL_GPIO_setPins(GPIO_IMU_PORT, GPIO_IMU_CS_PIN);
    return ok;
}

bool drv_imu660rc_read_id(uint8_t *id)
{
    if (id == NULL) { return false; }
    uint8_t value;
    if (!imu660rc_access(IMU660RC_WHO_AM_I, &value, 1U, true)) { return false; }
    *id = value;
    return true;
}

bool drv_imu660rc_reset(void)
{
    uint8_t value = 0x04U; /* FUNC_CFG_ACCESS.SW_POR，全局复位。 */
    return imu660rc_access(IMU660RC_FUNC_CFG_ACCESS, &value, 1U, false);
}

bool drv_imu660rc_configure(void)
{
    /* 沿用逐飞量程和低通配置，ODR改为两路统一120Hz高性能模式。
     * CTRL4.DRDY_MASK 在传感器启动稳定前屏蔽数据就绪标志。 */
    static const uint8_t settings[][2] = {
        {0x12U, 0x44U}, /* CTRL3：BDU、IF_INC。 */
        {0x15U, 0x04U}, /* CTRL6：陀螺仪±2000°/s。 */
        {0x17U, 0x02U}, /* CTRL8：加速度±8g。 */
        {0x16U, 0x01U}, /* CTRL7：陀螺仪LPF1。 */
        {0x18U, 0x08U}, /* CTRL9：加速度LPF2。 */
        {0x13U, 0x08U}, /* CTRL4：数据就绪稳定期屏蔽。 */
        {0x10U, 0x06U}, /* CTRL1：高性能、120Hz。 */
        {0x11U, 0x06U}  /* CTRL2：高性能、120Hz。 */
    };
    uint8_t value;
    if (!imu660rc_access(IMU660RC_FUNC_CFG_ACCESS, &value, 1U, true) ||
        (value & 0xC4U) != 0U) { return false; }
    for (size_t i = 0; i < sizeof(settings) / sizeof(settings[0]); i++) {
        value = settings[i][1];
        if (!imu660rc_access(settings[i][0], &value, 1U, false) ||
            !imu660rc_access(settings[i][0], &value, 1U, true) ||
            value != settings[i][1]) { return false; }
    }
    return true;
}

static int16_t imu660rc_signed_le16(const uint8_t *data)
{
    int32_t value = (int32_t) data[0] | ((int32_t) data[1] << 8);
    return (int16_t) (value >= 32768 ? value - 65536 : value);
}

drv_imu660rc_result_t drv_imu660rc_read_sample(drv_imu660rc_sample_t *sample)
{
    if (sample == NULL) { return DRV_IMU660RC_ERROR; }
    uint8_t status;
    if (!imu660rc_access(IMU660RC_STATUS_REG, &status, 1U, true)) {
        return DRV_IMU660RC_ERROR;
    }
    if ((status & 0x03U) != 0x03U) { return DRV_IMU660RC_NOT_READY; }
    uint8_t data[12];
    if (!imu660rc_access(IMU660RC_OUTX_L_G, data, sizeof(data), true)) {
        return DRV_IMU660RC_ERROR;
    }
    drv_imu660rc_sample_t value = {
        .gyro_x = imu660rc_signed_le16(data),
        .gyro_y = imu660rc_signed_le16(data + 2),
        .gyro_z = imu660rc_signed_le16(data + 4),
        .acc_x = imu660rc_signed_le16(data + 6),
        .acc_y = imu660rc_signed_le16(data + 8),
        .acc_z = imu660rc_signed_le16(data + 10)
    };
    *sample = value;
    return DRV_IMU660RC_SAMPLE_READY;
}
