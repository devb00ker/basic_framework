#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "big_yaw_speed_control.h"

// Only hardware time is stubbed; exercise the actual firmware speed PID.
float DWT_GetDeltaT(uint32_t *counter) { ++*counter; return 0.001f; }

static PIDInstance make_pid(void)
{
    PIDInstance pid;
    PID_Init_Config_s config = {
        .Kp = GIMBAL_BIG_YAW_SPEED_KP,
        .MaxOut = GIMBAL_BIG_YAW_CURRENT_LIMIT,
        .IntegralLimit = GIMBAL_BIG_YAW_SPIN_INTEGRAL_LIMIT,
        .Improve = PID_Integral_Limit,
    };
    PIDInit(&pid, &config);
    return pid;
}

static float run_model(int use_integral, int sign)
{
    PIDInstance pid = make_pid();
    BigYawSetSpinIntegral(&pid, use_integral);
    float speed = 0;
    for (unsigned i=0; i<10000; ++i) {
        float output = PIDCalculate(&pid, speed, sign*200.0f);
        assert(fabsf(output) <= GIMBAL_BIG_YAW_CURRENT_LIMIT);
        assert(fabsf(pid.Iout) <= GIMBAL_BIG_YAW_SPIN_INTEGRAL_LIMIT);
        // Synthetic stable plant with friction/load: no real-motor prediction.
        float steady_speed = 0.04f*output - sign*20.0f;
        speed += 0.001f/0.08f*(steady_speed-speed);
    }
    return fabsf(sign*200.0f-speed);
}

int main(void)
{
    PIDInstance pid = make_pid();
    for (int sign=-1; sign<=1; sign+=2) {
        BigYawSetSpinIntegral(&pid, 1);
        for (unsigned i=0; i<5000; ++i)
            PIDCalculate(&pid, 0, sign*200.0f);
        assert(fabsf(pid.Iout-sign*GIMBAL_BIG_YAW_SPIN_INTEGRAL_LIMIT) < 0.01f);
        assert(fabsf(pid.Output) <= GIMBAL_BIG_YAW_CURRENT_LIMIT);
        // Exit spin, lose IMU feedback, home, stop or re-enable: no stale I.
        BigYawSetSpinIntegral(&pid, 0);
        assert(pid.Ki == 0 && pid.Iout == 0 && pid.ITerm == 0 && pid.Last_ITerm == 0);
        // Driver still evaluates stopped motors; integration must stay zero.
        for (unsigned i=0; i<5000; ++i)
            PIDCalculate(&pid, 0, sign*200.0f);
        assert(pid.Iout == 0);
        BigYawSetSpinIntegral(&pid, 1);
        PIDCalculate(&pid, 0, sign*200.0f);
        assert(fabsf(pid.Iout) < 10.0f);
        assert(run_model(1, sign) < run_model(0, sign)*0.05f);
        BigYawSetSpinIntegral(&pid, 0);
        BigYawSetSpinIntegral(&pid, 1);
        for (unsigned i=0; i<5000; ++i)
            PIDCalculate(&pid, -sign*300, sign*300);
        assert(fabsf(pid.Iout) <= GIMBAL_BIG_YAW_SPIN_INTEGRAL_LIMIT);
        assert(fabsf(pid.Output) <= GIMBAL_BIG_YAW_CURRENT_LIMIT);
    }
    puts("PASS: production speed PID, bounded integral, both signs, stop/exit reset and synthetic steady-load error.");
    return 0;
}
