#ifndef CAMERA_YAW_HOLD_H
#define CAMERA_YAW_HOLD_H

#include <math.h>
#include <stdint.h>

#include "gimbal_tuning.h"

typedef struct
{
    float last_chassis_heading_deg;
    float speed_feedforward_dps;
    float heading_target_deg;
    float relative_target_deg;
    float heading_error_deg;
    uint8_t tracking;
} CameraYawHold;

static inline float CameraYawSpinLoad(const CameraYawHold *hold, float small_yaw_deg,
                                      float small_min_deg, float small_max_deg)
{
    if (!hold->tracking)
        return -1.0f;

    const float joint_limit = small_yaw_deg < 0.0f ? -small_min_deg : small_max_deg;
    const float joint_load = fabsf(small_yaw_deg) / (joint_limit * CAMERA_SPIN_SMALL_YAW_TRAVEL_FRACTION);
    const float rate_load = fabsf(hold->speed_feedforward_dps) / CAMERA_SPIN_YAW_RATE_DPS;
    const float error_load = fabsf(hold->heading_error_deg) / CAMERA_SPIN_HEADING_ERROR_DEG;
    return fmaxf(joint_load, fmaxf(rate_load, error_load));
}

static inline float CameraYawHoldStep(CameraYawHold *hold, uint8_t enabled,
                                      float camera_heading_deg, float joint_heading_deg,
                                      float input_step_deg, float dt)
{
    if (!enabled || !isfinite(camera_heading_deg) || !isfinite(joint_heading_deg) ||
        !(dt > 0.0f && dt <= CAMERA_YAW_IMU_TIMEOUT_MS * 0.001f))
    {
        *hold = (CameraYawHold){0};
        return 0.0f;
    }

    // Both yaw encoders and the continuous IMU heading increase CCW.
    const float chassis_heading = camera_heading_deg - joint_heading_deg;
    const float chassis_delta = hold->tracking ? chassis_heading - hold->last_chassis_heading_deg : 0.0f;
    if (!hold->tracking)
        hold->heading_target_deg = camera_heading_deg;
    hold->last_chassis_heading_deg = chassis_heading;
    hold->tracking = 1u;

    const float chassis_rate = chassis_delta / dt;
    if (fabsf(chassis_rate) > CAMERA_YAW_MAX_SAMPLE_RATE_DPS)
    {
        *hold = (CameraYawHold){0};
        return 0.0f;
    }

    if (fabsf(input_step_deg) > 0.0001f)
        hold->heading_target_deg = fmaxf(camera_heading_deg - GIMBAL_YAW_TARGET_LEAD_DEG,
            fminf(camera_heading_deg + GIMBAL_YAW_TARGET_LEAD_DEG, hold->heading_target_deg));
    hold->heading_target_deg += input_step_deg;
    hold->heading_error_deg = hold->heading_target_deg - camera_heading_deg;
    // Keep the field heading even when a joint target reaches its travel limit.
    hold->relative_target_deg = joint_heading_deg + hold->heading_error_deg;

    const float max_feedforward = GIMBAL_BIG_YAW_MAX_SPEED_DPS - CAMERA_YAW_CORRECTION_RESERVE_DPS;
    const float target_speed = fmaxf(-max_feedforward, fminf(max_feedforward, -chassis_rate));
    const float blend = dt / (CAMERA_YAW_FEEDFORWARD_FILTER_S + dt);
    hold->speed_feedforward_dps += blend * (target_speed - hold->speed_feedforward_dps);
    return -chassis_delta;
}

#endif
