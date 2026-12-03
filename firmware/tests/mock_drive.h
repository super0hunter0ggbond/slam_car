#ifndef MOCK_DRIVE_H
#define MOCK_DRIVE_H

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t load, cc[2];
    bool running;
} GPTIMER_Regs;
extern GPTIMER_Regs mock_timers[2];
extern uint32_t mock_primask, mock_gpio_pending, mock_gpio_pins, mock_ms;
extern uint32_t mock_encoder_priority;
extern bool mock_encoder_enabled;
extern GPTIMER_Regs mock_speed_timer;
extern uint32_t mock_timer_event;
extern void (*mock_on_restore)(void);

#define PWM_0_INST (&mock_timers[0])
#define PWM_1_INST (&mock_timers[1])
#define DL_TIMER_CC_0_INDEX 0U
#define DL_TIMER_CC_1_INDEX 1U
#define ENCODER_PORT 0U
#define ENCODER_ENCODER_RA_PIN (1U << 4)
#define ENCODER_ENCODER_RB_PIN (1U << 5)
#define ENCODER_ENCODER_LA_PIN (1U << 10)
#define ENCODER_ENCODER_LB_PIN (1U << 11)
#define ENCODER_INT_IRQN 0U
#define ENCODER_INT_IIDX 1U
#define DL_INTERRUPT_GROUP_1 1U
#define SPEED_TICK_INST (&mock_speed_timer)
#define SPEED_TICK_INST_INT_IRQN 1U
#define SPEED_TICK_INST_IRQHandler TIMG0_IRQHandler
#define DL_TIMERG_INTERRUPT_ZERO_EVENT 1U
#define DL_TIMER_IIDX_ZERO 1U

static inline uint32_t __get_PRIMASK(void) { return mock_primask; }
static inline void __disable_irq(void) { mock_primask = 1U; }
static inline void __set_PRIMASK(uint32_t mask)
{
    mock_primask = mask;
    if (mask == 0U && mock_on_restore != 0) {
        void (*callback)(void) = mock_on_restore;
        mock_on_restore = 0;
        callback();
    }
}
static inline uint32_t DL_Timer_getLoadValue(GPTIMER_Regs *timer)
{ return timer->load; }
static inline void DL_Timer_setCaptureCompareValue(GPTIMER_Regs *timer, uint32_t value, unsigned int channel)
{ assert(channel < 2U && value <= timer->load); timer->cc[channel] = value; }
static inline void DL_Timer_startCounter(GPTIMER_Regs *timer)
{
    assert(timer->cc[0] == 3197U && timer->cc[1] == 3197U);
    timer->running = true;
}
static inline void DL_TimerG_startCounter(GPTIMER_Regs *timer)
{ assert(timer == SPEED_TICK_INST); timer->running = true; }
static inline void DL_TimerG_clearInterruptStatus(GPTIMER_Regs *timer, uint32_t events)
{ assert(timer == SPEED_TICK_INST && events == DL_TIMERG_INTERRUPT_ZERO_EVENT); mock_timer_event = 0; }
static inline uint32_t DL_TimerG_getPendingInterrupt(GPTIMER_Regs *timer)
{
    assert(timer == SPEED_TICK_INST && timer->running);
    uint32_t event = mock_timer_event;
    mock_timer_event = 0;
    return event;
}
static inline uint32_t DL_GPIO_getEnabledInterruptStatus(unsigned int gpio, uint32_t pins)
{ assert(gpio == ENCODER_PORT); return mock_gpio_pending & pins; }
static inline void DL_GPIO_clearInterruptStatus(unsigned int gpio, uint32_t pins)
{ assert(gpio == ENCODER_PORT); mock_gpio_pending &= ~pins; }
static inline uint32_t DL_GPIO_readPins(unsigned int gpio, uint32_t pins)
{ assert(gpio == ENCODER_PORT); return mock_gpio_pins & pins; }
static inline uint32_t DL_Interrupt_getPendingGroup(unsigned int group)
{ assert(group == DL_INTERRUPT_GROUP_1); return mock_gpio_pending ? ENCODER_INT_IIDX : 0U; }
static inline void NVIC_SetPriority(unsigned int irq, unsigned int priority)
{
    if (irq == ENCODER_INT_IRQN) {
        mock_encoder_priority = priority;
    } else {
        assert(irq == SPEED_TICK_INST_INT_IRQN && priority == 2U);
    }
}
static inline void NVIC_ClearPendingIRQ(unsigned int irq)
{ assert(irq == ENCODER_INT_IRQN || irq == SPEED_TICK_INST_INT_IRQN); }
static inline void NVIC_EnableIRQ(unsigned int irq)
{
    assert(irq == ENCODER_INT_IRQN || irq == SPEED_TICK_INST_INT_IRQN);
    if (irq == ENCODER_INT_IRQN) {
        mock_encoder_enabled = true;
    }
}

#endif
