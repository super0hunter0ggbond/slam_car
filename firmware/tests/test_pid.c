#include "pid.h"
#include <assert.h>
#include <stdio.h>

int main(void)
{
    PidTypeDef pid;
    const float gains[3] = {2.0f, 0.5f, 1.0f};
    PID_Init(&pid, PID_POSITION, gains, 100.0f, 3.0f);
    assert(PID_Calc(&pid, 0.0f, 2.0f) == 7.0f);
    assert(PID_Calc(&pid, 0.0f, 2.0f) == 6.0f);
    PID_SetFeedforward(&pid, 0.5f);
    assert(PID_Calc(&pid, 0.0f, 2.0f) == 8.0f);
    assert(PID_Calc(&pid, 0.0f, 100.0f) == 100.0f);
    assert(pid.Iout == 3.0f);
    assert(PID_Calc(&pid, 100.0f, 0.0f) == -100.0f);
    assert(pid.Iout == -3.0f);
    PID_clear(&pid);
    assert(pid.out == 0.0f && pid.error[0] == 0.0f && pid.error[2] == 0.0f);
    assert(pid.Kp == 2.0f && pid.Kf == 0.5f && pid.max_out == 100.0f);

    PID_Init(&pid, PID_DELTA, gains, 10.0f, 3.0f);
    assert(PID_Calc(&pid, 0.0f, 2.0f) == 7.0f);
    assert(PID_Calc(&pid, 0.0f, 2.0f) == 6.0f);
    assert(PID_Calc(&pid, 0.0f, 2.0f) == 7.0f);
    assert(PID_Calc(&pid, 0.0f, 100.0f) == 10.0f);
    assert(PID_Calc(&pid, 100.0f, 0.0f) == -10.0f);
    float previous_error = pid.error[0];
    PID_SetFeedforward(&pid, 0.75f);
    pid_reset(&pid, 3.0f, 4.0f, 5.0f);
    assert(pid.out == 0.0f && pid.Kp == 3.0f && pid.Ki == 4.0f && pid.Kd == 5.0f);
    assert(pid.error[0] == previous_error && pid.Kf == 0.75f);
    PID_Init(NULL, PID_POSITION, gains, 1.0f, 1.0f);
    PID_Init(&pid, PID_POSITION, NULL, 1.0f, 1.0f);
    PID_SetFeedforward(NULL, 1.0f);
    PID_clear(NULL);
    pid_reset(NULL, 0.0f, 0.0f, 0.0f);
    assert(PID_Calc(NULL, 1.0f, 2.0f) == 0.0f);
    puts("PASS: PID position/delta, feedforward, integral/output limits, clear/reset and null inputs");
    return 0;
}
