#include "drv_time.h"
#include "ti_msp_dl_config.h"

#define DRV_TIME_TICKS_PER_MS (CPUCLK_FREQ / 1000U)
#if DRV_TIME_TICKS_PER_MS == 0 || DRV_TIME_TICKS_PER_MS > 0x1000000U
#error "SysTick 的毫秒分频超出硬件范围"
#endif

static volatile uint32_t drv_time_milliseconds;

void drv_time_init(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    drv_time_milliseconds = 0;
    /* CMSIS 将 SysTick 设为最低优先级，不抢占三路 UART。 */
    (void) SysTick_Config(DRV_TIME_TICKS_PER_MS);
    __set_PRIMASK(mask);
}

uint32_t drv_time_ms(void)
{
    return drv_time_milliseconds;
}

void SysTick_Handler(void)
{
    drv_time_milliseconds++;
}
