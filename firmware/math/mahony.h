#ifndef MAHONY_H
#define MAHONY_H

#include <stdbool.h>

typedef struct {
    float q[4]; /* 顺序w,x,y,z，模块坐标到参考坐标的旋转。 */
} mahony_t;

/* 根据重力方向初始化倾角，初始航向为0；加速度单位g。 */
bool mahony_init(mahony_t *state, float ax, float ay, float az);
/* 三轴角速度单位°/s，加速度单位g，dt单位秒；kp为重力方向校正增益。
 * 加速度模长不在0.8~1.2g时仅积分陀螺仪；没有绝对航向观测。 */
bool mahony_update(mahony_t *state, float gx, float gy, float gz,
                   float ax, float ay, float az, float dt, float kp);
/* ZYX欧拉角，输出单位度：roll/yaw为[-180,180]，pitch为[-90,90]。 */
void mahony_euler(const mahony_t *state, float *roll, float *pitch, float *yaw);

#endif
