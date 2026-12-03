#include "app_uart.h"
#include "app_drive.h"
#include "drv_time.h"
#include <string.h>

#define APP_UART_READ_CHUNK 64U
#define APP_UART_TWIST_FRAME_SIZE 11U
#define APP_UART_FRAME_GAP_MS 30U

static app_uart_rx_handler_t app_uart_handlers[DRV_UART_COUNT];
volatile app_orangepi_uart_rx_t app_orangepi_uart_rx;
static uint8_t app_uart_twist_frame[APP_UART_TWIST_FRAME_SIZE];
static size_t app_uart_twist_used;
static uint32_t app_uart_twist_last_byte_ms;

/* CRC-16/CCITT-FALSE，覆盖类型、长度、序号和载荷。 */
uint16_t app_uart_crc16(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0; i < length; i++) {
        crc ^= (uint16_t) data[i] << 8;
        for (unsigned int bit = 0; bit < 8U; bit++) {
            uint16_t polynomial = (crc & 0x8000U) != 0U ? 0x1021U : 0U;
            crc = (uint16_t) ((crc << 1) ^ polynomial);
        }
    }
    return crc;
}

static uint16_t app_uart_read_le16(const uint8_t *data)
{
    return (uint16_t) ((uint16_t) data[0] | ((uint16_t) data[1] << 8));
}

static int16_t app_uart_read_signed(const uint8_t *data)
{
    int32_t raw = app_uart_read_le16(data);
    return (int16_t) (raw >= 32768 ? raw - 65536 : raw);
}

/* 坏帧可能吞掉下一帧的开头，保留仍可能是帧头的后缀。 */
static void app_uart_twist_resync(void)
{
    for (size_t i = 1U; i < app_uart_twist_used; i++) {
        if (app_uart_twist_frame[i] == 0xAAU &&
            (i + 1U == app_uart_twist_used || app_uart_twist_frame[i + 1U] == 0x55U)) {
            app_uart_twist_used -= i;
            memmove(app_uart_twist_frame, app_uart_twist_frame + i, app_uart_twist_used);
            return;
        }
    }
    app_uart_twist_used = 0U;
}

static bool app_uart_twist_receive(uint8_t byte, uint32_t now)
{
    if (app_uart_twist_used != 0U &&
        (uint32_t) (now - app_uart_twist_last_byte_ms) >= APP_UART_FRAME_GAP_MS) {
        app_uart_twist_used = 0U;
        app_orangepi_uart_rx.twist_rejected++;
    }
    if (app_uart_twist_used == 0U && byte != 0xAAU) {
        return false;
    }

    app_uart_twist_frame[app_uart_twist_used++] = byte;
    app_uart_twist_last_byte_ms = now;
    while ((app_uart_twist_used >= 2U && app_uart_twist_frame[1] != 0x55U) ||
           (app_uart_twist_used >= 3U && app_uart_twist_frame[2] != 0x02U) ||
           (app_uart_twist_used >= 4U && app_uart_twist_frame[3] != 4U)) {
        app_uart_twist_resync();
        app_orangepi_uart_rx.twist_rejected++;
    }
    if (app_uart_twist_used == APP_UART_TWIST_FRAME_SIZE) {
        if (app_uart_crc16(app_uart_twist_frame + 2, 7U) ==
            app_uart_read_le16(app_uart_twist_frame + 9)) {
            int16_t linear = app_uart_read_signed(app_uart_twist_frame + 5);
            int16_t angular = app_uart_read_signed(app_uart_twist_frame + 7);
            if (app_drive_set_serial_twist(app_uart_twist_frame[4], linear, angular)) {
                app_orangepi_uart_rx.twist_frames++;
                app_orangepi_uart_rx.last_sequence = app_uart_twist_frame[4];
                app_orangepi_uart_rx.last_linear = linear;
                app_orangepi_uart_rx.last_angular = angular;
            } else {
                app_orangepi_uart_rx.twist_rejected++;
            }
            app_uart_twist_used = 0U;
        } else {
            app_uart_twist_resync();
            app_orangepi_uart_rx.twist_rejected++;
        }
    }
    return true;
}

/* 保留未收完的文本，换行后再更新最近一条完整消息。 */
static void app_uart_orangepi_receive(drv_uart_port_t port, const uint8_t *data,
                                    size_t length)
{
    app_orangepi_uart_rx.rx_bytes += (uint32_t) length;
    (void) port;
    uint32_t now = drv_time_ms();
    for (size_t i = 0; i < length; i++) {
        uint8_t byte = data[i];
        if (app_uart_twist_receive(byte, now)) {
            continue;
        }
        uint8_t used = app_orangepi_uart_rx.pending_length;
        if (byte == '\n') {
            for (size_t j = 0; j < used; j++) {
                app_orangepi_uart_rx.last_line[j] = app_orangepi_uart_rx.pending_line[j];
            }
            app_orangepi_uart_rx.last_line[used] = '\0';
            app_orangepi_uart_rx.pending_line[0] = '\0';
            app_orangepi_uart_rx.pending_length = 0U;
            app_orangepi_uart_rx.line_count++;
        } else if (byte != '\r' && used < APP_ORANGEPI_UART_LINE_CAPACITY - 1U) {
            app_orangepi_uart_rx.pending_line[used] = (char) byte;
            app_orangepi_uart_rx.pending_line[used + 1U] = '\0';
            app_orangepi_uart_rx.pending_length = used + 1U;
        }
    }
    /* 未识别文本只留在Watch，不回显或ACK，避免污染上行二进制遥测。 */
}

void app_uart_init(void)
{
    app_orangepi_uart_rx = (app_orangepi_uart_rx_t) {0};
    app_uart_twist_used = 0U;
    drv_uart_init();
    drv_time_init();
    for (unsigned int i = 0; i < DRV_UART_COUNT; i++) {
        app_uart_handlers[i] = NULL;
    }
    (void) app_uart_set_rx_handler(DRV_UART_ORANGEPI_BRIDGE, app_uart_orangepi_receive);
}

bool app_uart_set_rx_handler(drv_uart_port_t port, app_uart_rx_handler_t handler)
{
    if ((unsigned int) port >= (unsigned int) DRV_UART_COUNT) {
        return false;
    }
    app_uart_handlers[port] = handler;
    return true;
}

static void app_uart_process_port(drv_uart_port_t port)
{
    uint8_t data[APP_UART_READ_CHUNK];
    app_uart_rx_handler_t handler = app_uart_handlers[port];
    if (handler == NULL) {
        return;
    }
    size_t length = drv_uart_read(port, data, sizeof(data));
    if (length != 0U) {
        handler(port, data, length);
    }
}

void app_uart_process(void)
{
    /* 每轮每路最多处理一块，避免某一路连续数据占满主循环。 */
    for (unsigned int i = 0; i < DRV_UART_COUNT; i++) {
        app_uart_process_port((drv_uart_port_t) i);
    }
}
