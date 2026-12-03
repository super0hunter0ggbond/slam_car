#include "drv_uart.h"
#include "ti_msp_dl_config.h"

#define DRV_UART_BUFFER_SIZE 256U
#define DRV_UART_BUFFER_MASK (DRV_UART_BUFFER_SIZE - 1U)

typedef struct {
    uint8_t data[DRV_UART_BUFFER_SIZE];
    volatile uint16_t head;
    volatile uint16_t tail;
} drv_uart_ring_t;

typedef struct {
    drv_uart_ring_t rx;
    drv_uart_ring_t tx;
    volatile uint32_t rx_dropped;
    volatile uint32_t rx_overrun;
    volatile uint32_t rx_errors;
    volatile uint32_t rx_bytes;
} drv_uart_state_t;

static UART_Regs *const drv_uart_devices[DRV_UART_COUNT] = {
    UART_1_INST, orangepi_bridge_uart_INST, UART_3_INST
};
static const IRQn_Type drv_uart_irqs[DRV_UART_COUNT] = {
    UART_1_INST_INT_IRQN, orangepi_bridge_uart_INST_INT_IRQN, UART_3_INST_INT_IRQN
};
/* 保留全局符号，供 Watch 查看各串口的接收计数。 */
drv_uart_state_t drv_uart_states[DRV_UART_COUNT];

/* 保留原 PRIMASK，调用前已关中断时不会意外开启。 */
static uint32_t drv_uart_critical_enter(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    return mask;
}

static void drv_uart_critical_exit(uint32_t mask)
{
    __set_PRIMASK(mask);
}

static bool drv_uart_valid(drv_uart_port_t port)
{
    return (unsigned int) port < (unsigned int) DRV_UART_COUNT;
}

static bool drv_uart_ring_push(drv_uart_ring_t *ring, uint8_t value)
{
    uint16_t next = (uint16_t) ((ring->head + 1U) & DRV_UART_BUFFER_MASK);
    if (next == ring->tail) {
        return false;
    }
    ring->data[ring->head] = value;
    ring->head = next;
    return true;
}

static bool drv_uart_ring_pop(drv_uart_ring_t *ring, uint8_t *value)
{
    if (ring->head == ring->tail) {
        return false;
    }
    *value = ring->data[ring->tail];
    ring->tail = (uint16_t) ((ring->tail + 1U) & DRV_UART_BUFFER_MASK);
    return true;
}

/* 首次调用主动填 FIFO，后续由 TX FIFO 空中断续传。 */
static void drv_uart_fill_tx(drv_uart_port_t port)
{
    UART_Regs *uart = drv_uart_devices[port];
    drv_uart_ring_t *ring = &drv_uart_states[port].tx;
    uint8_t value;

    while (!DL_UART_Main_isTXFIFOFull(uart)) {
        if (!drv_uart_ring_pop(ring, &value)) {
            break;
        }
        DL_UART_Main_transmitData(uart, value);
    }
    if (ring->head == ring->tail) {
        DL_UART_Main_disableInterrupt(uart, DL_UART_MAIN_INTERRUPT_TX);
    } else {
        DL_UART_Main_enableInterrupt(uart, DL_UART_MAIN_INTERRUPT_TX);
    }
}

static void drv_uart_drain_rx(drv_uart_port_t port)
{
    UART_Regs *uart = drv_uart_devices[port];
    drv_uart_state_t *state = &drv_uart_states[port];
    uint32_t received = 0U;

    while (!DL_UART_Main_isRXFIFOEmpty(uart)) {
        uint8_t value = DL_UART_Main_receiveData(uart);
        received++;
        if (!drv_uart_ring_push(&state->rx, value)) {
            state->rx_dropped++;
        }
    }
    state->rx_bytes += received;
}

static void drv_uart_handle_event(drv_uart_port_t port, DL_UART_IIDX event)
{
    switch (event) {
        case DL_UART_MAIN_IIDX_TX:
            drv_uart_fill_tx(port);
            break;
        case DL_UART_MAIN_IIDX_RX:
        case DL_UART_MAIN_IIDX_RX_TIMEOUT_ERROR:
            drv_uart_drain_rx(port);
            break;
        case DL_UART_MAIN_IIDX_OVERRUN_ERROR:
            drv_uart_states[port].rx_overrun++;
            drv_uart_drain_rx(port);
            break;
        case DL_UART_MAIN_IIDX_BREAK_ERROR:
        case DL_UART_MAIN_IIDX_PARITY_ERROR:
        case DL_UART_MAIN_IIDX_FRAMING_ERROR:
        case DL_UART_MAIN_IIDX_NOISE_ERROR:
            drv_uart_states[port].rx_errors++;
            drv_uart_drain_rx(port);
            break;
        default:
            break;
    }
}

static void drv_uart_service_irq(drv_uart_port_t port)
{
    DL_UART_IIDX event;
    /* 读取 IIDX 已确认对应中断，不能在处理结束后再次清除该原因。 */
    while ((event = DL_UART_Main_getPendingInterrupt(drv_uart_devices[port])) !=
           DL_UART_MAIN_IIDX_NO_INTERRUPT) {
        drv_uart_handle_event(port, event);
    }
}

void drv_uart_init(void)
{
    uint32_t mask = drv_uart_critical_enter();
    SYSCFG_DL_init();
    for (unsigned int i = 0; i < DRV_UART_COUNT; i++) {
        drv_uart_states[i].rx.head = 0;
        drv_uart_states[i].rx.tail = 0;
        drv_uart_states[i].tx.head = 0;
        drv_uart_states[i].tx.tail = 0;
        drv_uart_states[i].rx_dropped = 0;
        drv_uart_states[i].rx_overrun = 0;
        drv_uart_states[i].rx_errors = 0;
        drv_uart_states[i].rx_bytes = 0;
        DL_UART_Main_disableInterrupt(drv_uart_devices[i], DL_UART_MAIN_INTERRUPT_TX);
        NVIC_SetPriority(drv_uart_irqs[i], 2U);
        NVIC_ClearPendingIRQ(drv_uart_irqs[i]);
        NVIC_EnableIRQ(drv_uart_irqs[i]);
    }
    drv_uart_critical_exit(mask);
}

size_t drv_uart_write(drv_uart_port_t port, const uint8_t *data, size_t length)
{
    size_t count = 0;
    if (!drv_uart_valid(port) || data == NULL) {
        return 0;
    }
    uint32_t mask = drv_uart_critical_enter();
    while (count < length) {
        if (!drv_uart_ring_push(&drv_uart_states[port].tx, data[count])) {
            break;
        }
        count++;
    }
    drv_uart_fill_tx(port);
    drv_uart_critical_exit(mask);
    return count;
}

bool drv_uart_write_frame(drv_uart_port_t port, const uint8_t *data, size_t length)
{
    if (!drv_uart_valid(port) || data == NULL || length == 0U ||
        length > DRV_UART_BUFFER_MASK) { return false; }
    drv_uart_ring_t *ring = &drv_uart_states[port].tx;
    uint16_t head = ring->head;
    size_t used = (head - ring->tail) & DRV_UART_BUFFER_MASK;
    if (length > DRV_UART_BUFFER_MASK - used) { return false; }
    /* ISR只消费tail；未发布的head之后的数据不会被ISR读取。 */
    for (size_t i = 0; i < length; i++) {
        ring->data[head] = data[i];
        head = (uint16_t) ((head + 1U) & DRV_UART_BUFFER_MASK);
    }
    uint32_t mask = drv_uart_critical_enter();
    ring->head = head;
    drv_uart_fill_tx(port);
    drv_uart_critical_exit(mask);
    return true;
}

size_t drv_uart_read(drv_uart_port_t port, uint8_t *data, size_t capacity)
{
    size_t count = 0;
    if (!drv_uart_valid(port) || data == NULL) {
        return 0;
    }
    uint32_t mask = drv_uart_critical_enter();
    while (count < capacity) {
        if (!drv_uart_ring_pop(&drv_uart_states[port].rx, &data[count])) {
            break;
        }
        count++;
    }
    drv_uart_critical_exit(mask);
    return count;
}

bool drv_uart_tx_busy(drv_uart_port_t port)
{
    if (!drv_uart_valid(port)) {
        return false;
    }
    uint32_t mask = drv_uart_critical_enter();
    drv_uart_ring_t *ring = &drv_uart_states[port].tx;
    bool busy = (ring->head != ring->tail) ||
                DL_UART_Main_isBusy(drv_uart_devices[port]);
    drv_uart_critical_exit(mask);
    return busy;
}

bool drv_uart_get_stats(drv_uart_port_t port, drv_uart_stats_t *stats)
{
    if (!drv_uart_valid(port) || stats == NULL) {
        return false;
    }
    uint32_t mask = drv_uart_critical_enter();
    stats->rx_dropped = drv_uart_states[port].rx_dropped;
    stats->rx_overrun = drv_uart_states[port].rx_overrun;
    stats->rx_errors = drv_uart_states[port].rx_errors;
    stats->rx_bytes = drv_uart_states[port].rx_bytes;
    drv_uart_critical_exit(mask);
    return true;
}

void UART1_IRQHandler(void)
{
    drv_uart_service_irq(DRV_UART_DEBUG);
}

void UART2_IRQHandler(void)
{
    drv_uart_service_irq(DRV_UART_ORANGEPI_BRIDGE);
}

void UART3_IRQHandler(void)
{
    drv_uart_service_irq(DRV_UART_WIRELESS);
}
