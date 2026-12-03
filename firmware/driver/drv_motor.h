#ifndef DRV_MOTOR_H
#define DRV_MOTOR_H

#include <stdbool.h>
#include <stdint.h>

#define DRV_MOTOR_PWM_MAX 999

/* 公开接口供主循环调用，不与ISR或其他调用者并发写PWM。 */

typedef enum {
    DRV_MOTOR_LEFT = 0,
    DRV_MOTOR_RIGHT,
    DRV_MOTOR_COUNT
} drv_motor_id_t;

/* SYSCFG_DL_init 后调用，先设置两路相同停止值再启动PWM。 */
void drv_motor_init(void);
/* 有符号开环PWM指令，不是RPM；限幅到±999，沿用源工程左反向/右正向。 */
bool drv_motor_set_pwm(drv_motor_id_t motor, int16_t pwm);
bool drv_motor_set_pair(int16_t left, int16_t right);
void drv_motor_stop(void);
int16_t drv_motor_get_pwm(drv_motor_id_t motor);

#endif
