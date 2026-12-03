#ifndef APP_UART_H
#define APP_UART_H

#include "drv_uart.h"

/* 回调中的数据仅在调用期间有效；回调由主循环执行，不在中断内执行。 */
typedef void (*app_uart_rx_handler_t)(drv_uart_port_t port,
                                    const uint8_t *data, size_t length);

#define APP_ORANGEPI_UART_LINE_CAPACITY 64U

/* 香橙派UART2接收状态；原始命令只有在CRC/范围/序号及状态机接受后更新。 */
typedef struct {
    uint32_t rx_bytes;
    uint32_t line_count;
    uint32_t twist_frames;
    uint32_t twist_rejected;
    int16_t last_linear;  /* 线缆原值，0.1RPM。 */
    int16_t last_angular; /* 线缆原值，0.01°/s。 */
    uint8_t last_sequence;
    uint8_t pending_length;
    char last_line[APP_ORANGEPI_UART_LINE_CAPACITY];
    char pending_line[APP_ORANGEPI_UART_LINE_CAPACITY];
} app_orangepi_uart_rx_t;

extern volatile app_orangepi_uart_rx_t app_orangepi_uart_rx;

void app_uart_init(void);
void app_uart_process(void);
/* UART2上下行统一CRC-16/CCITT-FALSE，不包含AA55帧头。 */
uint16_t app_uart_crc16(const uint8_t *data, size_t length);

/* 仅在主循环注册；未注册时保留驱动接收队列，允许直接调用 drv_uart_read。 */
bool app_uart_set_rx_handler(drv_uart_port_t port, app_uart_rx_handler_t handler);

#endif
