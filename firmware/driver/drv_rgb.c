#include "drv_rgb.h"
#include "ti_msp_dl_config.h"

void drv_rgb_set(bool red, bool green, bool blue)
{
    const uint32_t pins = GPIO_LED_R_PIN | GPIO_LED_G_PIN | GPIO_LED_B_PIN;
    /* RGB 为低电平有效，关闭的颜色输出高电平。 */
    const uint32_t levels = (red ? 0U : GPIO_LED_R_PIN) |
                            (green ? 0U : GPIO_LED_G_PIN) |
                            (blue ? 0U : GPIO_LED_B_PIN);
    DL_GPIO_writePinsVal(GPIO_LED_PORT, pins, levels);
}
