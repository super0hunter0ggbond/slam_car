#ifndef DRV_UART_H
#define DRV_UART_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum {
    DRV_UART_DEBUG = 0,     /* UART1：PA8/PA9 */
    DRV_UART_ORANGEPI_BRIDGE, /* UART2 香橙派：TX PB15，RX PB16 */
    DRV_UART_WIRELESS,      /* UART3 预留普通串口：TX PB12，RX PB13 */
    DRV_UART_COUNT
} drv_uart_port_t;

typedef struct {
    uint32_t rx_dropped;    /* 软件接收队列已满而丢弃的字节数 */
    uint32_t rx_overrun;    /* 硬件接收溢出中断次数 */
    uint32_t rx_errors;     /* 帧、校验、噪声及断线错误中断次数 */
    uint32_t rx_bytes;      /* 从硬件 FIFO 读出的字节数，包含软件队列丢弃项 */
} drv_uart_stats_t;

/* 上电时调用一次，包含系统及三路串口初始化，必须先于其他外设初始化。 */
void drv_uart_init(void);

/* 发送接口仅由主循环单生产者调用，不可在ISR/另一线程中并发调用。
 * 非阻塞发送，返回实际入队字节数；未入队部分由调用方稍后重试。 */
size_t drv_uart_write(drv_uart_port_t port, const uint8_t *data, size_t length);
/* 仅主循环单生产者调用；整帧入队，空间不足不写任何字节。最大255字节。
 * 数据复制时允许中断，仅发布队列头和启动FIFO时使用短临界区。 */
bool drv_uart_write_frame(drv_uart_port_t port, const uint8_t *data, size_t length);

/* 非阻塞读取，返回实际读出的字节数，支持包含 0 的二进制数据。 */
size_t drv_uart_read(drv_uart_port_t port, uint8_t *data, size_t capacity);

/* 队列非空或 UART 正忙时返回 true；硬件接收也可能置 BUSY。无效端口返回 false。 */
bool drv_uart_tx_busy(drv_uart_port_t port);
bool drv_uart_get_stats(drv_uart_port_t port, drv_uart_stats_t *stats);

#endif
