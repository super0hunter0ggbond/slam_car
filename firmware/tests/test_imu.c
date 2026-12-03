#include "ti_msp_dl_config.h"
#include "drv_imu660rc.h"
#include "app_imu.h"
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <math.h>

static bool cs_high, tx_full, rx_stuck, busy, rx_ready, hold_reset;
static uint8_t regs[128], device_id, tx_trace[20], rx_value, address, command;
static unsigned int sent, fail_byte;
static int fail_reg = -1, corrupt_reg = -1;
static uint32_t now;
uint32_t drv_time_ms(void) { return now; }

static void reset_registers(void)
{
    memset(regs, 0, sizeof(regs));
    regs[0x12] = 0x44U;
}

static void mock_init(void)
{
    reset_registers();
    cs_high = true;
    tx_full = rx_stuck = busy = rx_ready = hold_reset = false;
    device_id = 0x70U;
    fail_reg = corrupt_reg = -1;
}

void DL_GPIO_setPins(unsigned int port, uint32_t pins)
{
    assert(port == GPIO_IMU_PORT && pins == GPIO_IMU_CS_PIN);
    cs_high = true;
}
void DL_GPIO_clearPins(unsigned int port, uint32_t pins)
{
    assert(port == GPIO_IMU_PORT && pins == GPIO_IMU_CS_PIN && cs_high);
    cs_high = false;
    sent = 0U;
}
bool DL_SPI_isTXFIFOFull(unsigned int spi)
{ assert(spi == IMU_SPI_INST); return tx_full; }
bool DL_SPI_isRXFIFOEmpty(unsigned int spi)
{ assert(spi == IMU_SPI_INST); return rx_stuck || !rx_ready; }
bool DL_SPI_isBusy(unsigned int spi)
{ assert(spi == IMU_SPI_INST); return busy; }

void DL_SPI_transmitData8(unsigned int spi, uint8_t tx)
{
    assert(spi == IMU_SPI_INST && !cs_high && sent < sizeof(tx_trace));
    tx_trace[sent++] = tx;
    rx_value = 0xFFU;
    if (sent == 1U) {
        command = tx;
        address = tx & 0x7FU;
    } else if ((command & 0x80U) != 0U) {
        rx_value = address == 0x0FU ? device_id : regs[address];
        if (address == corrupt_reg) { rx_value ^= 1U; }
        if (address == 0x2DU) { regs[0x1E] &= (uint8_t) ~3U; }
        if ((regs[0x12] & 4U) != 0U) { address++; }
    } else {
        regs[address] = tx;
        if (address == 0x01U && tx == 4U) {
            reset_registers();
            if (hold_reset) { regs[0x01] = 4U; }
        }
    }
    rx_ready = !((int) (command & 0x7FU) == fail_reg && sent == fail_byte);
}
uint8_t DL_SPI_receiveData8(unsigned int spi)
{
    assert(spi == IMU_SPI_INST && rx_ready);
    rx_ready = false;
    return rx_value;
}

static void set_word(unsigned int reg, int16_t value)
{
    uint16_t bits = (uint16_t) value;
    regs[reg] = (uint8_t) bits;
    regs[reg + 1U] = (uint8_t) (bits >> 8);
}
static void make_data(void)
{
    set_word(0x22, -32768); set_word(0x24, 32767); set_word(0x26, -1);
    set_word(0x28, -100); set_word(0x2A, 1000); set_word(0x2C, 4098);
    regs[0x1E] = 3U;
}
static void test_driver(void)
{
    mock_init();
    drv_imu660rc_init();
    uint8_t id = 0x12U;
    assert(!drv_imu660rc_read_id(NULL));
    assert(drv_imu660rc_read_id(&id) && id == 0x70U);
    assert(sent == 2U && tx_trace[0] == 0x8FU && tx_trace[1] == 0U && cs_high);
    tx_full = true;
    id = 0x12U;
    assert(!drv_imu660rc_read_id(&id) && id == 0x12U && cs_high);
    tx_full = false; rx_stuck = true;
    assert(!drv_imu660rc_read_id(&id) && id == 0x12U && cs_high);
    rx_stuck = false; busy = true;
    assert(!drv_imu660rc_read_id(&id) && id == 0x12U && cs_high);
    busy = false;
    assert(drv_imu660rc_reset() && cs_high);
    assert(drv_imu660rc_configure());
    assert(regs[0x12] == 0x44 && regs[0x15] == 4 && regs[0x17] == 2);
    assert(regs[0x10] == 6 && regs[0x11] == 6 && regs[0x13] == 8);
    corrupt_reg = 0x15;
    assert(!drv_imu660rc_configure() && cs_high);
    corrupt_reg = -1;
    drv_imu660rc_sample_t sample = {0}, before = {0};
    assert(drv_imu660rc_read_sample(NULL) == DRV_IMU660RC_ERROR);
    for (uint8_t status = 0U; status < 3U; status++) {
        regs[0x1E] = status;
        assert(drv_imu660rc_read_sample(&sample) == DRV_IMU660RC_NOT_READY);
        assert(memcmp(&sample, &before, sizeof(sample)) == 0);
    }
    make_data();
    assert(drv_imu660rc_read_sample(&sample) == DRV_IMU660RC_SAMPLE_READY);
    assert(sent == 13U && tx_trace[0] == 0xA2U && cs_high);
    assert(sample.gyro_x == -32768 && sample.gyro_y == 32767 && sample.gyro_z == -1);
    assert(sample.acc_x == -100 && sample.acc_y == 1000 && sample.acc_z == 4098);
    before = sample;
    make_data();
    fail_reg = 0x22;
    for (fail_byte = 1U; fail_byte <= 13U; fail_byte++) {
        assert(drv_imu660rc_read_sample(&sample) == DRV_IMU660RC_ERROR && cs_high);
        assert(memcmp(&sample, &before, sizeof(sample)) == 0);
        make_data();
    }
    fail_reg = -1;
    assert(drv_imu660rc_read_sample(&sample) == DRV_IMU660RC_SAMPLE_READY);
}
static void tick(uint32_t elapsed)
{
    now += elapsed;
    app_imu_process();
}
static void start_application(void)
{
    app_imu_init();
    tick(49U); assert(app_imu_state.read_count == 0U);
    tick(1U); assert(app_imu_state.id_ok && !app_imu_state.configured);
    tick(29U); assert(!app_imu_state.configured);
    tick(1U); assert(app_imu_state.configured && !app_imu_state.data_valid);
    tick(100U);
}
static void test_application(void)
{
    mock_init(); now = 100U;
    start_application();
    make_data(); tick(10U);
    assert(app_imu_state.data_valid && app_imu_state.sample_count == 1U);
    assert(app_imu_state.raw.acc_z == 4098);
    assert(fabsf(app_imu_state.acc_z_g - 0.999912f) < 0.00001f);
    assert(fabsf(app_imu_state.gyro_z_dps + 0.07f) < 0.00001f);
    assert(fabsf(app_imu_state.gyro_x_dps + 2293.76f) < 0.001f);
    tick(10U); assert(app_imu_state.sample_count == 1U);
    /* 无新数据不得重复计数，200ms后失效，旧数值可供排查。 */
    tick(190U);
    assert(!app_imu_state.data_valid && !app_imu_state.configured);
    assert(app_imu_state.error_count == 1U && app_imu_state.raw.acc_z == 4098);
    tick(499U); assert(!app_imu_state.configured);
    tick(1U); tick(30U); tick(100U);
    make_data(); tick(10U);
    assert(app_imu_state.data_valid && app_imu_state.sample_count == 2U);
    /* 拔线读回全FF时，不得发布假的六轴数据。 */
    device_id = 0xFFU; make_data(); tick(10U);
    assert(!app_imu_state.id_ok && !app_imu_state.data_valid && app_imu_state.id == 0xFFU);
    assert(app_imu_state.sample_count == 2U && app_imu_state.error_count == 2U);
    device_id = 0x70U; tick(500U); tick(30U); tick(100U);
    make_data(); tx_full = true; tick(10U);
    assert(!app_imu_state.read_ok && !app_imu_state.data_valid);
    tx_full = false;
    /* 初始化写回不一致与复位未完成时都不能进入采样。 */
    mock_init(); app_imu_init(); tick(50U); corrupt_reg = 0x15; tick(30U);
    assert(!app_imu_state.configured && app_imu_state.error_count == 1U);
    mock_init(); hold_reset = true; app_imu_init(); tick(50U); tick(30U);
    assert(!app_imu_state.configured && app_imu_state.error_count == 1U);
    /* 毫秒计数回绕时仍能正常完成初始化和采样。 */
    mock_init(); now = UINT32_MAX - 20U;
    start_application(); make_data(); tick(10U);
    assert(app_imu_state.data_valid && app_imu_state.sample_count == 1U);
}
static void stationary_data(void)
{
    set_word(0x22, 2); set_word(0x24, -3); set_word(0x26, 4);
    set_word(0x28, 0); set_word(0x2A, 0); set_word(0x2C, 4098);
    regs[0x1E] = 3U;
}

static void stationary_samples(unsigned int count)
{
    for (unsigned int i = 0; i < count; i++) { stationary_data(); tick(10U); }
}

static void test_calibration_and_attitude(void)
{
    mock_init(); now = 1000U; start_application();
    stationary_samples(199U);
    assert(!app_imu_state.calibrated && app_imu_state.calibration_count == 199U);
    stationary_data(); set_word(0x22, 100); tick(10U);
    assert(app_imu_state.calibration_count == 0U && app_imu_state.calibration_restarts == 1U);
    stationary_samples(20U);
    stationary_data(); set_word(0x28, 410); tick(10U);
    assert(app_imu_state.calibration_count == 0U && !app_imu_state.calibrated);
    stationary_samples(20U);
    stationary_data(); tick(40U);
    assert(app_imu_state.calibration_count == 0U);
    stationary_samples(200U);
    assert(app_imu_state.calibrated && app_imu_state.attitude_valid);
    assert(app_imu_state.calibration_count == 200U);
    assert(fabsf(app_imu_state.gyro_bias_x_dps - 0.14f) < 0.00001f);
    assert(fabsf(app_imu_state.gyro_bias_y_dps + 0.21f) < 0.00001f);
    assert(fabsf(app_imu_state.gyro_bias_z_dps - 0.28f) < 0.00001f);
    assert(fabsf(app_imu_state.acc_z_g - 0.999912f) < 0.00001f);
    stationary_samples(50U);
    assert(fabsf(app_imu_state.gyro_x_corrected_dps) < 0.00001f);
    assert(fabsf(app_imu_state.gyro_z_corrected_dps) < 0.00001f);
    assert(fabsf(app_imu_state.roll_deg) < 0.001f && fabsf(app_imu_state.yaw_deg) < 0.001f);
    for (unsigned int i = 0; i < 100U; i++) {
        stationary_data(); set_word(0x26, 1290); tick(10U);
    }
    assert(fabsf(app_imu_state.yaw_deg - 90.02f) < 0.04f);
    /* 过长采样间隔不冒充有效连续积分；下一帧按重力重建姿态。 */
    stationary_data(); tick(60U);
    assert(app_imu_state.calibrated && !app_imu_state.attitude_valid);
    assert(app_imu_state.attitude_resets == 1U);
    stationary_samples(1U);
    assert(app_imu_state.attitude_valid && fabsf(app_imu_state.yaw_deg) < 0.001f);
    /* Watch请求能清校准状态；小幅高频角速度抖动不能被当成静止。 */
    app_imu_calibrate_request = true;
    app_imu_process();
    assert(!app_imu_calibrate_request && !app_imu_state.calibrated && !app_imu_state.attitude_valid);
    for (unsigned int i = 0; i < 200U; i++) {
        stationary_data(); set_word(0x22, (i & 1U) ? 14 : -14); tick(10U);
    }
    assert(!app_imu_state.calibrated && app_imu_state.calibration_count == 0U);
    stationary_samples(200U);
    assert(app_imu_state.calibrated && app_imu_state.attitude_valid);
    /* 通信故障不能留下可用姿态，恢复后重新校准。 */
    device_id = 0xFFU; tick(10U);
    assert(!app_imu_state.calibrated && !app_imu_state.attitude_valid && !app_imu_state.data_valid);
    device_id = 0x70U; tick(500U); tick(30U); tick(100U);
    stationary_samples(200U);
    assert(app_imu_state.calibrated && app_imu_state.attitude_valid);
    mock_init(); now = UINT32_MAX - 500U; start_application();
    stationary_samples(200U);
    assert(app_imu_state.calibrated && app_imu_state.attitude_valid);
}

static void test_reported_bias_and_vibration(void)
{
    /* 复现用户报告的静止零偏：1.40、-0.77、0.21°/s，加小幅量化噪声。 */
    mock_init(); now = 1000U; start_application();
    for (unsigned int i = 0; i < 200U; i++) {
        stationary_data();
        set_word(0x22, (int16_t) (20 + (int) (i % 3U) - 1));
        set_word(0x24, (int16_t) (-11 + (int) (i % 3U) - 1));
        set_word(0x26, 3);
        tick(10U);
    }
    assert(app_imu_state.calibrated && app_imu_state.attitude_valid);
    assert(app_imu_state.calibration_count == 200U && app_imu_state.error_count == 0U);
    assert(fabsf(app_imu_state.gyro_bias_x_dps - 1.4f) < 0.002f);
    assert(fabsf(app_imu_state.gyro_bias_y_dps + 0.77f) < 0.002f);
    puts("PASS: reported stationary bias gx=1.4, gy=-0.77 dps calibrates in 200 samples");

    /* 只用于验证拒绝路径的合成振动，不能据此断言实车雷达就是根因。 */
    mock_init(); now = 1000U; start_application();
    for (unsigned int i = 0; i < 200U; i++) {
        stationary_data();
        float phase = 2.0f * 3.14159265f * 12.0f * (float) i * 0.01f;
        set_word(0x22, (int16_t) (20 + (int) lroundf(7.0f * sinf(phase))));
        set_word(0x24, (int16_t) (-11 + (int) lroundf(6.0f * cosf(phase))));
        set_word(0x26, 3);
        tick(10U);
    }
    assert(!app_imu_state.calibrated && app_imu_state.calibration_count == 0U);
    assert(app_imu_state.calibration_restarts == 1U && app_imu_state.error_count == 0U);
    puts("PASS: synthetic 12Hz gyro variation rejects at the 200-sample variance gate");
}

int main(void)
{
    test_driver();
    test_application();
    test_calibration_and_attitude();
    test_reported_bias_and_vibration();
    puts("PASS: ID/config readback, 12-byte signed burst, TX/RX/busy and every-byte timeout");
    puts("PASS: startup/reset/settle, units, freshness, disconnect, retry and time wrap");
    puts("PASS: stationary calibration/motion/variance/gaps, corrected rates, yaw integration and recalibration");
    return 0;
}
