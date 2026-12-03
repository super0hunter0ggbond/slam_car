#ifndef DRV_TIME_H
#define DRV_TIME_H

#include <stdint.h>

/* 当前 32MHz 时钟下配置 SysTick 为 1ms；上电初始化一次。 */
void drv_time_init(void);
uint32_t drv_time_ms(void);

#endif
