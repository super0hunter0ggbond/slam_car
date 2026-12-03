#ifndef MOCK_UART_H
#define MOCK_UART_H
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

typedef enum {
    DL_UART_MAIN_IIDX_NO_INTERRUPT = 0,
    DL_UART_MAIN_IIDX_TX, DL_UART_MAIN_IIDX_RX,
    DL_UART_MAIN_IIDX_RX_TIMEOUT_ERROR, DL_UART_MAIN_IIDX_OVERRUN_ERROR,
    DL_UART_MAIN_IIDX_BREAK_ERROR, DL_UART_MAIN_IIDX_PARITY_ERROR,
    DL_UART_MAIN_IIDX_FRAMING_ERROR, DL_UART_MAIN_IIDX_NOISE_ERROR
} DL_UART_IIDX;
typedef unsigned int IRQn_Type;
typedef struct {
    uint8_t rx[4];
    size_t rx_head, rx_tail;
    uint8_t wire[8192];
    size_t wire_length, fifo_used;
    bool tx_enabled;
    DL_UART_IIDX pending;
} UART_Regs;
extern UART_Regs mock_devices[3];
extern uint32_t mock_primask;
extern unsigned int mock_nvic_enabled, mock_nvic_cleared;
#define UART_1_INST (&mock_devices[0])
#define orangepi_bridge_uart_INST (&mock_devices[1])
#define UART_3_INST (&mock_devices[2])
#define UART_1_INST_INT_IRQN 0U
#define orangepi_bridge_uart_INST_INT_IRQN 1U
#define UART_3_INST_INT_IRQN 2U
#define DL_UART_MAIN_INTERRUPT_TX 1U
#define CPUCLK_FREQ 32000000U
static inline uint32_t SysTick_Config(uint32_t ticks)
{ assert(ticks == 32000U); return 0U; }

static inline uint32_t __get_PRIMASK(void) { return mock_primask; }
static inline void __disable_irq(void) { mock_primask = 1U; }
static inline void __set_PRIMASK(uint32_t mask) { mock_primask = mask; }
void SYSCFG_DL_init(void);

#define GPIO_PORT 1U
#define GPIO_BUZZER_PIN (1U << 7)
void DL_GPIO_setPins(unsigned int port, uint32_t pins);
void DL_GPIO_clearPins(unsigned int port, uint32_t pins);
static inline void NVIC_SetPriority(IRQn_Type irq, unsigned int priority)
{ assert(irq < 3U && priority == 2U); }
static inline void NVIC_ClearPendingIRQ(IRQn_Type irq)
{ mock_nvic_cleared |= 1U << irq; }
static inline void NVIC_EnableIRQ(IRQn_Type irq)
{ mock_nvic_enabled |= 1U << irq; }
static inline bool DL_UART_Main_isTXFIFOFull(UART_Regs *uart)
{ return uart->fifo_used == 4U; }
static inline void DL_UART_Main_transmitData(UART_Regs *uart, uint8_t data)
{
    assert(uart->fifo_used < 4U && uart->wire_length < sizeof(uart->wire));
    uart->wire[uart->wire_length++] = data;
    uart->fifo_used++;
}
static inline bool DL_UART_Main_isRXFIFOEmpty(UART_Regs *uart)
{ return uart->rx_head == uart->rx_tail; }
static inline uint8_t DL_UART_Main_receiveData(UART_Regs *uart)
{ assert(uart->rx_head != uart->rx_tail); return uart->rx[uart->rx_tail++ % 4U]; }
static inline void DL_UART_Main_enableInterrupt(UART_Regs *uart, uint32_t mask)
{ assert(mask == DL_UART_MAIN_INTERRUPT_TX); uart->tx_enabled = true; }
static inline void DL_UART_Main_disableInterrupt(UART_Regs *uart, uint32_t mask)
{ assert(mask == DL_UART_MAIN_INTERRUPT_TX); uart->tx_enabled = false; }
static inline bool DL_UART_Main_isBusy(UART_Regs *uart)
{ return uart->fifo_used != 0U; }
static inline DL_UART_IIDX DL_UART_Main_getPendingInterrupt(UART_Regs *uart)
{
    DL_UART_IIDX event = uart->pending;
    uart->pending = DL_UART_MAIN_IIDX_NO_INTERRUPT;
    return event;
}
#endif
