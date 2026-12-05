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

static inline float CameraYawBigFeedforward(float counter_spin_rate, float desired_world_rate,
                                           float small_yaw_deg)
{
    const float recenter = fmaxf(-CAMERA_BIG_YAW_RECENTER_MAX_DPS,
        fminf(CAMERA_BIG_YAW_RECENTER_MAX_DPS, CAMERA_BIG_YAW_RECENTER_KP * small_yaw_deg));
    const float budget = GIMBAL_BIG_YAW_MAX_SPEED_DPS - CAMERA_YAW_CORRECTION_RESERVE_DPS;
    // Moving big yaw in the small joint's direction unloads that joint; its
    // encoder angle loop and residual velocity feedforward keep the world aim.
    return fmaxf(-budget, fminf(budget, counter_spin_rate + desired_world_rate + recenter));
}

/* desired_small_rate = desired_world_rate - chassis_rate - measured_big_rate.
 * Big feedforward is the filtered negative chassis rate. The small axis thus
 * absorbs residual motion immediately, before a large position error builds. */
static inline float CameraYawSmallResidual(float desired_world_rate, float big_feedforward,
                                          float measured_big_rate)
{
    const float residual = desired_world_rate + big_feedforward - measured_big_rate;
    return fmaxf(-CAMERA_SMALL_YAW_RESIDUAL_MAX_DPS, fminf(CAMERA_SMALL_YAW_RESIDUAL_MAX_DPS, residual));
}

static inline float CameraYawLimitSmallRate(float rate, float position, float lower, float upper)
{
    const float distance = rate > 0.0f ? upper - position : position - lower;
    const float blend = fmaxf(0.0f, fminf(1.0f, distance / CAMERA_SMALL_YAW_LIMIT_BLEND_DEG));
    return rate * blend;
}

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
