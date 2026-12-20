#include <assert.h>
#include <float.h>
#include <math.h>
#include <string.h>
#include "pid.h"

/* 2026-11-27 验证 PID 兼容入口、可选抗饱和、完整复位和同周期异常输出。 */
int main(void)
{
    PID_Info_TypeDef pid = {0}, legacy = {0};
    PID_Parameter_Typedef param = {.kp=2, .ki=1, .limit_integral=100, .limit_output=5};
    float array[7] = {2, 1, 0, 0, 0, 100, 5};
    PID_InitWithParam(&pid, PID_POSITION, &param);
    PID_Init(&legacy, PID_POSITION, array);
    for (unsigned i=0; i<5; ++i)
        assert(PID_Calculate(&pid, 2, 0) == PID_Calculate(&legacy, 2, 0));
    assert(pid.Integral == 10);

    param.anti_windup = true;
    PID_InitWithParam(&pid, PID_POSITION, &param);
    for (unsigned i=0; i<20; ++i)
        assert(PID_Calculate(&pid, 2, 0) == 4);
    assert(pid.Integral == 0);
    assert(PID_Calculate(&pid, -2, 0) == -4);
    param.ki = -1;
    PID_InitWithParam(&pid, PID_POSITION, &param);
    assert(PID_Calculate(&pid, 2, 0) == 2);
    assert(pid.Integral == 2);

    param.alpha = 0.5f;
    param.kd = 1;
    PID_InitWithParam(&pid, PID_POSITION, &param);
    PID_Calculate(&pid, 1, 0);
    PID_Reset(&pid);
    assert(pid.Integral == 0 && pid.Output == 0);
    assert(!pid.Dout_LPF.Initialized && pid.Dout_LPF.Output == 0);
    assert(pid.param.anti_windup && pid.param.kp == 2);

    assert(PID_Calculate(&pid, NAN, 0) == 0);
    assert(pid.ERRORHandler.Status == PID_CALC_NANINF);
    assert(pid.ERRORHandler.ErrorCount == 1);
    PID_InitWithParam(&pid, PID_POSITION, &param);
    pid.param.kp = FLT_MAX;
    assert(PID_Calculate(&pid, 2, 0) == 0);
    assert(pid.ERRORHandler.Status == PID_CALC_NANINF);
    param.limit_output = -1;
    PID_InitWithParam(&pid, PID_POSITION, &param);
    assert(pid.ERRORHandler.Status == PID_FAILED_INIT);
    assert(PID_Calculate(&pid, 1, 0) == 0);
    PID_Init(NULL, PID_POSITION, array);
    PID_Reset(NULL);
    assert(PID_Calculate(NULL, 1, 0) == 0);
    return 0;
}
