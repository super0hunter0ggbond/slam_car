#ifndef DRV_RGB_H
#define DRV_RGB_H

#include <stdbool.h>

/* 系统 GPIO 初始化后调用，true 表示点亮该颜色。 */
void drv_rgb_set(bool red, bool green, bool blue);

#endif
