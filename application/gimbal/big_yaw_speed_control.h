#ifndef BIG_YAW_SPEED_CONTROL_H
#define BIG_YAW_SPEED_CONTROL_H

#include "controller.h"
#include "gimbal_tuning.h"

// The motor task calculates PID even for stopped motors. Disable Ki and clear
// stored integration on stop, homing, IMU timeout and exit from spin tracking.
static inline void BigYawSetSpinIntegral(PIDInstance *speed, uint8_t tracking)
{
    if (tracking)
        speed->Ki = GIMBAL_BIG_YAW_SPIN_SPEED_KI;
    else
    {
        speed->Ki = 0.0f;
        speed->Iout = speed->ITerm = speed->Last_ITerm = 0.0f;
    }
}

#endif
