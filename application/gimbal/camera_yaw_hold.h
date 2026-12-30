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

typedef struct
{
    float last_heading_deg;
    float measured_rate_dps;
    float correction_dps;
    uint8_t valid;
} CameraYawGroundFeedback;

/* RC-only extra ground-heading feedback. Desired motion is included in the
 * damping term, so following the operator's yaw input is not treated as drift. */
static inline float CameraYawGroundFeedbackStep(CameraYawGroundFeedback *feedback,
    uint8_t enabled, float heading_deg, float heading_error_deg, float desired_rate_dps, float dt)
{
    if (!enabled || !isfinite(heading_deg) || !isfinite(heading_error_deg) ||
        !isfinite(desired_rate_dps) || !isfinite(dt) ||
        !(dt > 0.0f && dt <= CAMERA_YAW_IMU_TIMEOUT_MS * 0.001f))
    {
        *feedback = (CameraYawGroundFeedback){0};
        return 0.0f;
    }
    if (!feedback->valid)
    {
        feedback->last_heading_deg = heading_deg;
        feedback->valid = 1u;
        return 0.0f;
    }
    const float measured_rate = (heading_deg - feedback->last_heading_deg) / dt;
    feedback->last_heading_deg = heading_deg;
    if (!isfinite(measured_rate) || fabsf(measured_rate) > CAMERA_YAW_MAX_SAMPLE_RATE_DPS)
    {
        *feedback = (CameraYawGroundFeedback){0};
        return 0.0f;
    }
    const float blend = dt / (CAMERA_REMOTE_GROUND_RATE_FILTER_S + dt);
    feedback->measured_rate_dps += blend * (measured_rate - feedback->measured_rate_dps);
    const float correction = CAMERA_REMOTE_GROUND_ERROR_KP * heading_error_deg +
        CAMERA_REMOTE_GROUND_RATE_KD * (desired_rate_dps - feedback->measured_rate_dps);
    feedback->correction_dps = fmaxf(-CAMERA_REMOTE_GROUND_CORRECTION_MAX_DPS,
        fminf(CAMERA_REMOTE_GROUND_CORRECTION_MAX_DPS, correction));
    return feedback->correction_dps;
}

static inline float CameraYawBigFeedforwardWithTuning(float counter_spin_rate, float desired_world_rate,
                                                     float small_yaw_deg, float speed_limit,
                                                     float recenter_kp, float recenter_limit)
{
    const float recenter = fmaxf(-recenter_limit,
        fminf(recenter_limit, recenter_kp * small_yaw_deg));
    const float budget = speed_limit - CAMERA_YAW_CORRECTION_RESERVE_DPS;
    // Moving big yaw in the small joint's direction unloads that joint; its
    // encoder angle loop and residual velocity feedforward keep the world aim.
    return fmaxf(-budget, fminf(budget, counter_spin_rate + desired_world_rate + recenter));
}

static inline float CameraYawBigFeedforwardWithLimit(float counter_spin_rate, float desired_world_rate,
                                                     float small_yaw_deg, float speed_limit)
{
    return CameraYawBigFeedforwardWithTuning(counter_spin_rate, desired_world_rate, small_yaw_deg,
        speed_limit, CAMERA_BIG_YAW_RECENTER_KP, CAMERA_BIG_YAW_RECENTER_MAX_DPS);
}

static inline float CameraYawBigFeedforward(float counter_spin_rate, float desired_world_rate,
                                           float small_yaw_deg)
{
    return CameraYawBigFeedforwardWithLimit(counter_spin_rate, desired_world_rate,
                                           small_yaw_deg, GIMBAL_BIG_YAW_MAX_SPEED_DPS);
}

/* desired_small_rate = desired_world_rate - chassis_rate - measured_big_rate.
 * Big feedforward is the filtered negative chassis rate. The small axis thus
 * absorbs residual motion immediately, before a large position error builds. */
static inline float CameraYawSmallResidualWithLimit(float desired_world_rate, float big_feedforward,
                                                    float measured_big_rate, float residual_limit)
{
    const float residual = desired_world_rate + big_feedforward - measured_big_rate;
    return fmaxf(-residual_limit, fminf(residual_limit, residual));
}

static inline float CameraYawSmallResidual(float desired_world_rate, float big_feedforward,
                                          float measured_big_rate)
{
    return CameraYawSmallResidualWithLimit(desired_world_rate, big_feedforward,
                                            measured_big_rate, CAMERA_SMALL_YAW_RESIDUAL_MAX_DPS);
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

static inline float CameraYawHoldStepWithFilter(CameraYawHold *hold, uint8_t enabled,
                                      float camera_heading_deg, float joint_heading_deg,
                                      float input_step_deg, float dt, float speed_limit, float filter_s)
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

    const float max_feedforward = speed_limit - CAMERA_YAW_CORRECTION_RESERVE_DPS;
    const float target_speed = fmaxf(-max_feedforward, fminf(max_feedforward, -chassis_rate));
    const float blend = dt / (filter_s + dt);
    hold->speed_feedforward_dps += blend * (target_speed - hold->speed_feedforward_dps);
    return -chassis_delta;
}

static inline float CameraYawHoldStepWithLimit(CameraYawHold *hold, uint8_t enabled,
                                      float camera_heading_deg, float joint_heading_deg,
                                      float input_step_deg, float dt, float speed_limit)
{
    return CameraYawHoldStepWithFilter(hold, enabled, camera_heading_deg, joint_heading_deg,
        input_step_deg, dt, speed_limit, CAMERA_YAW_FEEDFORWARD_FILTER_S);
}

static inline float CameraYawHoldStep(CameraYawHold *hold, uint8_t enabled,
                                     float camera_heading_deg, float joint_heading_deg,
                                     float input_step_deg, float dt)
{
    return CameraYawHoldStepWithLimit(hold, enabled, camera_heading_deg, joint_heading_deg,
                                      input_step_deg, dt, GIMBAL_BIG_YAW_MAX_SPEED_DPS);
}

#endif
