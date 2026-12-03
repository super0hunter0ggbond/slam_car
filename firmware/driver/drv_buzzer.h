#ifndef DRV_BUZZER_H
#define DRV_BUZZER_H

#include <stdbool.h>

/* 系统 GPIO 初始化后调用，控制高电平有效的蜂鸣器。 */
void drv_buzzer_set(bool enabled);

#endif
