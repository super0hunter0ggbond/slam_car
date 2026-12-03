#include "mahony.h"
#include <assert.h>
#include <math.h>
#include <stddef.h>
#include <stdio.h>

#define RAD 0.01745329252f
static void near(float actual, float expected, float tolerance)
{ assert(fabsf(actual - expected) < tolerance); }
static void unit(const mahony_t *s)
{
    float norm = 0.0f;
    for (unsigned int i = 0; i < 4U; i++) { norm += s->q[i] * s->q[i]; }
    near(norm, 1.0f, 0.00001f);
}

int main(void)
{
    mahony_t s;
    float roll, pitch, yaw;
    assert(!mahony_init(NULL, 0, 0, 1));
    assert(!mahony_init(&s, 0, 0, 0));
    assert(!mahony_init(&s, NAN, 0, 1));
    assert(mahony_init(&s, 0, 0, 1));
    for (unsigned int i = 0; i < 1000U; i++) {
        assert(mahony_update(&s, 0, 0, 0, 0, 0, 1, 0.01f, 2));
    }
    mahony_euler(&s, &roll, &pitch, &yaw);
    near(roll, 0, 0.001f); near(pitch, 0, 0.001f); near(yaw, 0, 0.001f); unit(&s);
    /* 任意初始倾角直接根据重力对齐，初始航向为零。 */
    float r = 30 * RAD, p = -40 * RAD;
    assert(mahony_init(&s, -sinf(p), sinf(r) * cosf(p), cosf(r) * cosf(p)));
    mahony_euler(&s, &roll, &pitch, &yaw);
    near(roll, 30, 0.001f); near(pitch, -40, 0.001f); near(yaw, 0, 0.001f);
    assert(mahony_init(&s, 0, 0, -1));
    mahony_euler(&s, &roll, &pitch, &yaw); near(fabsf(roll), 180, 0.001f);
    /* 动态验证X/Y/Z轴及符号，避免欧拉角与陀螺轴错配。 */
    for (unsigned int axis = 0; axis < 3U; axis++) {
        assert(mahony_init(&s, 0, 0, 1));
        for (unsigned int i = 0; i < 100U; i++) {
            float theta = i * 0.9f * RAD;
            float ax = axis == 1U ? -sinf(theta) : 0;
            float ay = axis == 0U ? sinf(theta) : 0;
            float az = axis == 2U ? 1 : cosf(theta);
            assert(mahony_update(&s, axis == 0U ? 90 : 0, axis == 1U ? 90 : 0,
                                 axis == 2U ? 90 : 0, ax, ay, az, 0.01f, 2));
        }
        mahony_euler(&s, &roll, &pitch, &yaw); unit(&s);
        if (axis == 0U) { near(roll, 90, 0.03f); }
        if (axis == 1U) { near(pitch, 90, 0.05f); }
        if (axis == 2U) { near(yaw, 90, 0.03f); }
    }
    /* 加速度为零/明显受线性加速度影响时，仍按°/s正确积分。 */
    for (unsigned int invalid = 0; invalid < 2U; invalid++) {
        assert(mahony_init(&s, 0, 0, 1));
        for (unsigned int i = 0; i < 100U; i++) {
            float dt = (i & 1U) ? 0.015f : 0.005f;
            assert(mahony_update(&s, 0, 0, -90, 0, 0, invalid ? 2 : 0, dt, 2));
        }
        mahony_euler(&s, &roll, &pitch, &yaw); near(yaw, -90, 0.03f);
    }
    /* 重力校正应向正确倾角收敛，不应正反馈发散。 */
    assert(mahony_init(&s, 0, 0, 1));
    for (unsigned int i = 0; i < 600U; i++) {
        assert(mahony_update(&s, 0, 0, 0, 0, sinf(60 * RAD), cosf(60 * RAD), 0.01f, 2));
    }
    mahony_euler(&s, &roll, &pitch, &yaw); near(roll, 60, 0.01f);
    mahony_t before = s;
    assert(!mahony_update(&s, NAN, 0, 0, 0, 0, 1, 0.01f, 2));
    assert(!mahony_update(&s, 0, 0, 0, 0, 0, 1, 0, 2));
    assert(!mahony_update(&s, 0, 0, 0, 0, 0, 1, 0.1f, 2));
    for (unsigned int i = 0; i < 4U; i++) { assert(s.q[i] == before.q[i]); }
    puts("PASS: Mahony static/tilted/inverted, XYZ rotations, variable dt, accel rejection and convergence");
    return 0;
}
