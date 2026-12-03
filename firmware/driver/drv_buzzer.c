#include "drv_buzzer.h"
#include "ti_msp_dl_config.h"

void drv_buzzer_set(bool enabled)
{
    if (enabled) {
        DL_GPIO_setPins(GPIO_PORT, GPIO_BUZZER_PIN);
    } else {
        DL_GPIO_clearPins(GPIO_PORT, GPIO_BUZZER_PIN);
    }
}
