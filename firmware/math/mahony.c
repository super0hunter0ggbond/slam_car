/* 六轴Mahony比例反馈：测量重力与预测重力的叉积修正陀螺仪。
 * 独立数学实现，算法参考 x-io 的 quaternion-form Mahony AHRS 说明。
 * 不依赖外设、固定频率或共享全局状态。 */
#include "mahony.h"
#include <math.h>
#include <stddef.h>

#define DEG_TO_RAD 0.01745329252f
#define RAD_TO_DEG 57.29577951f

bool mahony_init(mahony_t *state, float ax, float ay, float az)
{
    float norm2 = ax * ax + ay * ay + az * az;
    if (state == NULL || !isfinite(norm2) || norm2 < 0.01f) { return false; }
    float roll = atan2f(ay, az);
    float pitch = atan2f(-ax, sqrtf(ay * ay + az * az));
    float cr = cosf(roll * 0.5f), sr = sinf(roll * 0.5f);
    float cp = cosf(pitch * 0.5f), sp = sinf(pitch * 0.5f);
    state->q[0] = cr * cp;
    state->q[1] = sr * cp;
    state->q[2] = cr * sp;
    state->q[3] = -sr * sp;
    return true;
}

bool mahony_update(mahony_t *state, float gx, float gy, float gz,
                   float ax, float ay, float az, float dt, float kp)
{
    if (state == NULL || !isfinite(gx) || !isfinite(gy) || !isfinite(gz) ||
        !isfinite(ax) || !isfinite(ay) || !isfinite(az) ||
        !isfinite(dt) || dt <= 0.0f || dt > 0.05f || !isfinite(kp) || kp < 0.0f) {
        return false;
    }
    float w = state->q[0], x = state->q[1], y = state->q[2], z = state->q[3];
    /* 单位转换始终执行，即使加速度无效也能正确积分角速度。 */
    gx *= DEG_TO_RAD; gy *= DEG_TO_RAD; gz *= DEG_TO_RAD;
    float a2 = ax * ax + ay * ay + az * az;
    if (a2 >= 0.64f && a2 <= 1.44f) {
        float inv = 1.0f / sqrtf(a2);
        ax *= inv; ay *= inv; az *= inv;
        float vx = 2.0f * (x * z - w * y);
        float vy = 2.0f * (w * x + y * z);
        float vz = 1.0f - 2.0f * (x * x + y * y);
        gx += kp * (ay * vz - az * vy);
        gy += kp * (az * vx - ax * vz);
        gz += kp * (ax * vy - ay * vx);
    }
    float half_dt = dt * 0.5f;
    mahony_t next = {{
        w + (-x * gx - y * gy - z * gz) * half_dt,
        x + ( w * gx + y * gz - z * gy) * half_dt,
        y + ( w * gy - x * gz + z * gx) * half_dt,
        z + ( w * gz + x * gy - y * gx) * half_dt
    }};
    float q2 = 0.0f;
    for (unsigned int i = 0; i < 4U; i++) { q2 += next.q[i] * next.q[i]; }
    if (!isfinite(q2) || q2 < 0.01f) { return false; }
    float inv = 1.0f / sqrtf(q2);
    for (unsigned int i = 0; i < 4U; i++) { next.q[i] *= inv; }
    *state = next;
    return true;
}

void mahony_euler(const mahony_t *state, float *roll, float *pitch, float *yaw)
{
    if (state == NULL || roll == NULL || pitch == NULL || yaw == NULL) { return; }
    float w = state->q[0], x = state->q[1], y = state->q[2], z = state->q[3];
    float sine = 2.0f * (w * y - z * x);
    sine = sine > 1.0f ? 1.0f : (sine < -1.0f ? -1.0f : sine);
    *roll = atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y)) * RAD_TO_DEG;
    *pitch = asinf(sine) * RAD_TO_DEG;
    *yaw = atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z)) * RAD_TO_DEG;
}
