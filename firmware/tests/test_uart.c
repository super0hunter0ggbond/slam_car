#include "ti_msp_dl_config.h"
#include "app_uart.h"
#include "app_drive.h"
#include "app_telemetry.h"
#include "app_imu.h"
#include "drv_time.h"
#include "drv_encoder.h"
#include <stdio.h>
#include <string.h>

UART_Regs mock_devices[3];
uint32_t mock_primask;
unsigned int mock_nvic_enabled, mock_nvic_cleared;
void UART1_IRQHandler(void);
void UART2_IRQHandler(void);
void UART3_IRQHandler(void);
void SysTick_Handler(void);
static void (*const interrupts[3])(void) = {
    UART1_IRQHandler, UART2_IRQHandler, UART3_IRQHandler
};

static bool mock_buzzer_on;
static unsigned int mock_buzzer_starts;
static unsigned int mock_twist_calls;
static uint8_t mock_twist_sequence;
static int16_t mock_twist_linear, mock_twist_angular;
volatile app_imu_state_t app_imu_state;
static drv_encoder_snapshot_t mock_encoder_snapshot;
bool drv_encoder_get_snapshot(drv_encoder_snapshot_t *snapshot)
{ *snapshot = mock_encoder_snapshot; return true; }

bool app_drive_set_serial_twist(uint8_t sequence, int16_t linear, int16_t angular)
{
    mock_twist_calls++;
    mock_twist_sequence = sequence;
    mock_twist_linear = linear;
    mock_twist_angular = angular;
    return true;
}

void SYSCFG_DL_init(void)
{
    memset(mock_devices, 0, sizeof(mock_devices));
    mock_nvic_enabled = mock_nvic_cleared = 0;
    mock_buzzer_on = false;
    mock_buzzer_starts = 0U;
}

void DL_GPIO_setPins(unsigned int port, uint32_t pins)
{
    assert(port == GPIO_PORT && pins == GPIO_BUZZER_PIN);
    mock_buzzer_on = true;
    mock_buzzer_starts++;
}

void DL_GPIO_clearPins(unsigned int port, uint32_t pins)
{
    assert(port == GPIO_PORT && pins == GPIO_BUZZER_PIN);
    mock_buzzer_on = false;
}

static void inject(unsigned int port, uint8_t value)
{
    UART_Regs *uart = &mock_devices[port];
    assert(uart->rx_head - uart->rx_tail < 4U);
    uart->rx[uart->rx_head++ % 4U] = value;
    uart->pending = DL_UART_MAIN_IIDX_RX;
    interrupts[port]();
}

static void drain_tx(unsigned int port)
{
    UART_Regs *uart = &mock_devices[port];
    unsigned int budget = 1000U;
    while (uart->tx_enabled) {
        assert(budget-- != 0U);
        uart->fifo_used = 0;
        uart->pending = DL_UART_MAIN_IIDX_TX;
        interrupts[port]();
    }
    uart->fifo_used = 0;
}

static void test_driver(void)
{
    uint8_t input[300], output[300];
    for (size_t i = 0; i < sizeof(input); i++) { input[i] = (uint8_t) i; }
    mock_primask = 1U;
    drv_uart_init();
    assert(mock_primask == 1U);
    mock_primask = 0U;
    drv_uart_init();
    assert(mock_primask == 0U);
    assert(mock_nvic_enabled == 7U && mock_nvic_cleared == 7U);

    for (unsigned int p = 0; p < 3U; p++) {
        drv_uart_port_t port = (drv_uart_port_t) p;
        assert(!mock_devices[p].tx_enabled);
        /* 单字节、二进制零值、无回调时保留接收数据。 */
        inject(p, 0U);
        app_uart_process();
        assert(drv_uart_read(port, output, sizeof(output)) == 1U && output[0] == 0U);
        /* 超容量发送必须返回部分长度，靠 TX 空中断持续送出。 */
        assert(drv_uart_write(port, input, sizeof(input)) == 255U);
        assert(mock_devices[p].wire_length == 4U && mock_devices[p].tx_enabled);
        assert(drv_uart_write(port, input + 255, 45U) == 4U);
        assert(drv_uart_write(port, input, 1U) == 0U);
        drain_tx(p);
        assert(mock_devices[p].wire_length == 259U);
        assert(memcmp(mock_devices[p].wire, input, 259U) == 0);
        assert(!drv_uart_tx_busy(port));
        /* 队列回绕与空闲后重启。 */
        assert(drv_uart_write(port, input, 7U) == 7U);
        drain_tx(p);
        assert(memcmp(mock_devices[p].wire + 259U, input, 7U) == 0);
        for (size_t i = 0; i < 300U; i++) { inject(p, input[i]); }
        drv_uart_stats_t stats;
        assert(drv_uart_get_stats(port, &stats));
        assert(stats.rx_dropped == 45U);
        assert(drv_uart_read(port, output, sizeof(output)) == 255U);
        assert(memcmp(output, input, 255U) == 0);
        assert(drv_uart_read(port, output, sizeof(output)) == 0U);
        for (size_t i = 0; i < 100U; i++) { inject(p, input[i]); }
        assert(drv_uart_read(port, output, sizeof(output)) == 100U);
        assert(memcmp(output, input, 100U) == 0);
        mock_devices[p].pending = DL_UART_MAIN_IIDX_OVERRUN_ERROR;
        interrupts[p]();
        mock_devices[p].pending = DL_UART_MAIN_IIDX_FRAMING_ERROR;
        interrupts[p]();
        assert(drv_uart_get_stats(port, &stats));
        assert(stats.rx_overrun == 1U && stats.rx_errors == 1U);
        assert(mock_primask == 0U);
    }
    assert(drv_uart_write((drv_uart_port_t) -1, input, 1U) == 0U);
    assert(drv_uart_read(DRV_UART_COUNT, output, 1U) == 0U);
    assert(drv_uart_write(DRV_UART_DEBUG, NULL, 1U) == 0U);
    assert(drv_uart_read(DRV_UART_DEBUG, NULL, 1U) == 0U);
    assert(!drv_uart_get_stats(DRV_UART_COUNT, NULL));
    mock_primask = 1U;
    assert(drv_uart_write(DRV_UART_DEBUG, input, 0U) == 0U);
    assert(mock_primask == 1U);
    mock_primask = 0U;
}

static unsigned int callback_count[3];
static size_t callback_bytes[3];
static void receive_callback(drv_uart_port_t port, const uint8_t *data, size_t length)
{
    assert(data != NULL && length > 0U && length <= 64U);
    assert(mock_primask == 0U);
    callback_count[port]++;
    callback_bytes[port] += length;
}

static void test_application(void)
{
    app_uart_init();
    const uint8_t echo_data[] = {'h', 'e', 'l', 'l', 'o', '\r', '\n', 0U};
    for (size_t i = 0; i < sizeof(echo_data); i++) {
        inject(DRV_UART_ORANGEPI_BRIDGE, echo_data[i]);
        if (i == 1U) {
            app_uart_process();
            assert(app_orangepi_uart_rx.line_count == 0U);
            assert(app_orangepi_uart_rx.pending_line[0] == 'h');
            assert(app_orangepi_uart_rx.pending_line[1] == 'e');
            assert(app_orangepi_uart_rx.pending_line[2] == '\0');
        }
    }
    app_uart_process();
    assert(app_orangepi_uart_rx.rx_bytes == sizeof(echo_data));
    assert(app_orangepi_uart_rx.line_count == 1U);
    for (size_t i = 0; i < 5U; i++) {
        assert(app_orangepi_uart_rx.last_line[i] == (char) echo_data[i]);
    }
    assert(app_orangepi_uart_rx.last_line[5] == '\0');
    drain_tx(DRV_UART_ORANGEPI_BRIDGE);
    UART_Regs *bridge = &mock_devices[DRV_UART_ORANGEPI_BRIDGE];
    assert(bridge->wire_length == 0U); /* 文本只保留Watch，禁止回显。 */
    assert(mock_devices[DRV_UART_DEBUG].wire_length == 0U);
    assert(mock_devices[DRV_UART_WIRELESS].wire_length == 0U);

    for (unsigned int p = 0; p < 3U; p++) {
        assert(app_uart_set_rx_handler((drv_uart_port_t) p, receive_callback));
        for (size_t i = 0; i < 80U; i++) { inject(p, (uint8_t) i); }
    }
    app_uart_process();
    for (unsigned int p = 0; p < 3U; p++) {
        assert(callback_count[p] == 1U && callback_bytes[p] == 64U);
    }
    app_uart_process();
    app_uart_process();
    for (unsigned int p = 0; p < 3U; p++) {
        assert(callback_count[p] == 2U && callback_bytes[p] == 80U);
    }
    assert(!app_uart_set_rx_handler(DRV_UART_COUNT, receive_callback));
}

static void test_orangepi_twist_frames(void)
{
    const uint8_t frame[] = {0xAA, 0x55, 0x02, 0x04, 0x06, 0xF4, 0x01, 0x6C, 0xEE, 0x22, 0x6A};
    app_uart_init();
    for (size_t i = 0; i < sizeof(frame); i++) {
        inject(DRV_UART_ORANGEPI_BRIDGE, frame[i]);
        app_uart_process();
        assert(mock_twist_calls == (i + 1U == sizeof(frame) ? 1U : 0U));
    }
    assert(mock_twist_sequence == 6U && mock_twist_linear == 500 && mock_twist_angular == -4500);
    assert(app_orangepi_uart_rx.twist_frames == 1U);
    assert(mock_devices[DRV_UART_ORANGEPI_BRIDGE].wire_length == 0U);

    for (size_t i = 0; i < sizeof(frame); i++) {
        inject(DRV_UART_ORANGEPI_BRIDGE, (uint8_t) (frame[i] ^ (i == 5U ? 1U : 0U)));
    }
    app_uart_process();
    assert(mock_twist_calls == 1U && app_orangepi_uart_rx.twist_rejected == 1U);

    /* 截断的帧紧接一帧有效数据，仍应重新同步。 */
    for (size_t i = 0; i < 6U; i++) { inject(DRV_UART_ORANGEPI_BRIDGE, frame[i]); }
    for (size_t i = 0; i < sizeof(frame); i++) { inject(DRV_UART_ORANGEPI_BRIDGE, frame[i]); }
    app_uart_process();
    assert(mock_twist_calls == 2U && app_orangepi_uart_rx.twist_frames == 2U);
}

/* 旧遥控端口的数据不得进入香橙派速度解析。 */
static void test_unused_uart_isolation(void)
{
    const uint8_t frame[] = {0xAA, 0x55, 0x02, 0x04, 0x06, 0xF4, 0x01, 0x6C, 0xEE, 0x22, 0x6A};
    app_uart_init();
    unsigned int calls = mock_twist_calls;
    for (size_t i = 0; i < sizeof(frame); i++) { inject(DRV_UART_WIRELESS, frame[i]); }
    app_uart_process();
    assert(mock_twist_calls == calls);
    assert(!mock_buzzer_on);
    uint8_t data[sizeof(frame)];
    assert(drv_uart_read(DRV_UART_WIRELESS, data, sizeof(data)) == sizeof(frame));
    assert(memcmp(data, frame, sizeof(frame)) == 0);
}

static uint32_t read_u32(const uint8_t *data)
{
    return (uint32_t) data[0] | ((uint32_t) data[1] << 8) |
           ((uint32_t) data[2] << 16) | ((uint32_t) data[3] << 24);
}

static void advance_ms(unsigned int ms)
{ for (unsigned int i = 0; i < ms; i++) { SysTick_Handler(); } }

static void check_report(const uint8_t *frame)
{
    assert(frame[0] == 0xAA && frame[1] == 0x55 && frame[2] == 0x81 && frame[3] == 29);
    uint16_t crc = app_uart_crc16(frame + 2, 32U);
    assert(frame[34] == (uint8_t) crc && frame[35] == (uint8_t) (crc >> 8));
}

static void test_whole_frame_queue(void)
{
    drv_uart_init();
    uint8_t filler[250] = {0}, frame[36];
    memset(frame, 0xA5, sizeof(frame));
    assert(drv_uart_write(DRV_UART_ORANGEPI_BRIDGE, filler, sizeof(filler)) == sizeof(filler));
    assert(!drv_uart_write_frame(DRV_UART_ORANGEPI_BRIDGE, frame, sizeof(frame)));
    drain_tx(DRV_UART_ORANGEPI_BRIDGE);
    assert(mock_devices[1].wire_length == sizeof(filler));
    assert(drv_uart_write_frame(DRV_UART_ORANGEPI_BRIDGE, frame, sizeof(frame)));
    drain_tx(DRV_UART_ORANGEPI_BRIDGE);
    assert(mock_devices[1].wire_length == sizeof(filler) + sizeof(frame));
    assert(memcmp(mock_devices[1].wire + sizeof(filler), frame, sizeof(frame)) == 0);
    assert(!drv_uart_write_frame(DRV_UART_COUNT, frame, sizeof(frame)));
    assert(!drv_uart_write_frame(DRV_UART_DEBUG, NULL, 1U));
    assert(!drv_uart_write_frame(DRV_UART_DEBUG, frame, 256U));
    mock_primask = 1U;
    assert(drv_uart_write_frame(DRV_UART_DEBUG, frame, sizeof(frame)));
    assert(mock_primask == 1U);
    mock_primask = 0U;
}

static void test_telemetry(void)
{
    app_uart_init(); app_telemetry_init();
    assert(app_uart_crc16((const uint8_t *) "123456789", 9U) == 0x29B1U);
    app_imu_state = (app_imu_state_t) {0};
    mock_encoder_snapshot = (drv_encoder_snapshot_t) {0};
    app_telemetry_process();
    assert(app_telemetry_state.frames_sent == 0U);
    advance_ms(10U); app_telemetry_process(); drain_tx(1U);
    const uint8_t *f = mock_devices[1].wire;
    check_report(f);
    assert(f[4] == 0U && f[5] == 0U && read_u32(f + 6) == 10U);
    assert(f[30] == 0xFF && f[31] == 0xFF && f[32] == 0xFF && f[33] == 0xFF);
    mock_encoder_snapshot.valid = true;
    mock_encoder_snapshot.t_ms = 18U;
    mock_encoder_snapshot.sample_id = 1U;
    mock_encoder_snapshot.periods = 1U;
    mock_encoder_snapshot.channel[DRV_ENCODER_LEFT].total_count = -5678;
    mock_encoder_snapshot.channel[DRV_ENCODER_RIGHT].total_count = 1234;
    app_imu_state.configured = app_imu_state.data_valid = app_imu_state.id_ok = true;
    app_imu_state.calibrated = app_imu_state.attitude_valid = true;
    app_imu_state.sample_count = 1U; app_imu_state.last_sample_ms = 19U;
    app_imu_state.gyro_x_corrected_dps = 1.25f;
    app_imu_state.gyro_y_corrected_dps = -2.5f;
    app_imu_state.raw.acc_z = 4098;
    advance_ms(10U); app_telemetry_process(); drain_tx(1U);
    f += 36;
    check_report(f);
    assert(f[4] == 1U && f[5] == 0x3FU);
    /* Python标准库独立生成的跨语言黄金帧，避免发送/校验实现同时出错。 */
    const uint8_t golden[] = {0xAA, 0x55, 0x81, 0x1D, 0x01, 0x3F, 0x14, 0x00, 0x00, 0x00, 0xD2, 0x04, 0x00, 0x00, 0xD2, 0xE9, 0xFF, 0xFF, 0x7D, 0x00, 0x06, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x10, 0x02, 0x00, 0x01, 0x00, 0xFB, 0x24};
    assert(memcmp(f, golden, sizeof(golden)) == 0);
    assert(read_u32(f + 10) == 1234U && read_u32(f + 14) == (uint32_t) -5678);
    assert(f[18] == 125U && f[19] == 0U && f[20] == 6U && f[21] == 0xFFU);
    assert(f[28] == 2U && f[29] == 0x10U && f[30] == 2U && f[32] == 1U);
    advance_ms(10U); app_telemetry_process(); drain_tx(1U);
    f += 36; check_report(f);
    assert((f[5] & (APP_TELEMETRY_ENC_NEW | APP_TELEMETRY_IMU_NEW)) == 0U);
    app_imu_state.gyro_x_corrected_dps = 400.0f;
    app_imu_state.gyro_y_corrected_dps = -400.0f;
    mock_encoder_snapshot.periods = 2U;
    advance_ms(10U); app_telemetry_process(); drain_tx(1U);
    f += 36; check_report(f);
    assert((f[5] & 0xC0U) == 0xC0U && f[18] == 0xFF && f[19] == 0x7F && f[20] == 0 && f[21] == 0x80);
    advance_ms(10U); app_telemetry_process(); drain_tx(1U);
    f += 36; check_report(f);
    assert((f[5] & 0x3FU) == 0U); /* 已超过30ms数据年龄。 */
    /* 发送拥堵不写半帧、不补发；期间下行控轮仍处理。 */
    drv_uart_init(); app_telemetry_init();
    uint8_t filler[250] = {0};
    assert(drv_uart_write(DRV_UART_ORANGEPI_BRIDGE, filler, sizeof(filler)) == sizeof(filler));
    advance_ms(10U); app_telemetry_process();
    assert(app_telemetry_state.frames_dropped == 1U && app_telemetry_state.frames_sent == 0U);
    unsigned int calls = mock_twist_calls;
    const uint8_t command_frame[] = {0xAA,0x55,2,4,6,0xF4,1,0x6C,0xEE,0x22,0x6A};
    for (size_t i = 0; i < sizeof(command_frame); i++) { inject(1U, command_frame[i]); }
    app_uart_process(); assert(mock_twist_calls == calls + 1U);
    drain_tx(1U); assert(mock_devices[1].wire_length == sizeof(filler));
    advance_ms(30U); app_telemetry_process(); drain_tx(1U);
    assert(app_telemetry_state.slots_skipped == 2U);
    check_report(mock_devices[1].wire + sizeof(filler));
    assert(mock_devices[1].wire[sizeof(filler) + 4U] == 3U);
    app_telemetry_enabled = false; advance_ms(100U); app_telemetry_process();
    assert(app_telemetry_state.frames_sent == 1U);
    /* 序号255->0和发送队列连续回绕。 */
    drv_uart_init(); app_telemetry_init();
    for (unsigned int i = 0; i < 260U; i++) {
        mock_devices[1].wire_length = 0U;
        advance_ms(10U); app_telemetry_process(); drain_tx(1U);
        assert(mock_devices[1].wire_length == 36U);
        check_report(mock_devices[1].wire);
        assert(mock_devices[1].wire[4] == (uint8_t) i);
    }
}

static void test_calibration_flag_transition(void)
{
    app_uart_init(); app_telemetry_init();
    app_imu_state = (app_imu_state_t) {0};
    mock_encoder_snapshot = (drv_encoder_snapshot_t) {0};
    mock_encoder_snapshot.valid = true;
    mock_encoder_snapshot.sample_id = 1U;
    mock_encoder_snapshot.periods = 1U;
    app_imu_state.id_ok = app_imu_state.configured = app_imu_state.data_valid = true;
    app_imu_state.sample_count = 1U;
    app_imu_state.gyro_x_dps = 1.4f;
    app_imu_state.gyro_y_dps = -0.77f;
    advance_ms(10U); app_telemetry_process(); drain_tx(1U);
    const uint8_t *first = mock_devices[1].wire;
    check_report(first);
    assert(first[5] == 0x0FU && first[18] == 140U);

    app_imu_state.calibrated = app_imu_state.attitude_valid = true;
    app_imu_state.calibration_count = 200U;
    app_imu_state.gyro_x_corrected_dps = 0.01f;
    app_imu_state.gyro_y_corrected_dps = -0.02f;
    app_imu_state.sample_count++;
    app_imu_state.last_sample_ms = 10U;
    mock_encoder_snapshot.sample_id++;
    mock_encoder_snapshot.t_ms = 10U;
    /* Watch状态先变化，尚未到下个上报时隙时，最近一帧当然仍是旧flags。 */
    app_telemetry_process();
    assert(app_telemetry_state.frames_sent == 1U && app_telemetry_state.last_flags == 0x0FU);
    advance_ms(10U); app_telemetry_process(); drain_tx(1U);
    const uint8_t *second = first + 36U;
    check_report(second);
    assert(second[5] == 0x3FU && app_telemetry_state.last_flags == second[5]);
    assert(second[18] == 1U && second[19] == 0U); /* 同一帧已切换到扣偏角速度。 */
    assert(app_telemetry_state.frames_sent == 2U && app_telemetry_state.frames_dropped == 0U);
}

int main(void)
{
    app_uart_init();
    assert(app_uart_set_rx_handler(DRV_UART_ORANGEPI_BRIDGE, NULL));
    test_driver();
    test_application();
    test_orangepi_twist_frames();
    test_unused_uart_isolation();
    test_whole_frame_queue();
    test_telemetry();
    test_calibration_flag_transition();
    puts("PASS: three UART IRQ queues, overflow, wrap, app dispatch, Watch text without echo, twist CRC/resync and UART3 isolation");
    puts("PASS: atomic TX frames, telemetry bytes/CRC/ages/flags/mapping, drops, control coexistence and sequence wrap");
    puts("PASS: calibration transition 0x0F to 0x3F on next report, corrected gyro and raw UART bytes agree");
    return 0;
}
