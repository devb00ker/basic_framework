#ifndef REMOTE_YAW_CONTINUITY_H
#define REMOTE_YAW_CONTINUITY_H

#include "camera_yaw_hold.h"

typedef enum {
    REMOTE_YAW_OK = 0, REMOTE_YAW_IMU_INVALID = 1, REMOTE_YAW_BAD_DT = 2,
    REMOTE_YAW_NONFINITE = 3, REMOTE_YAW_RATE_SPIKE = 4, REMOTE_YAW_RATE_PERSISTENT = 5
} RemoteYawReason;

typedef struct {
    uint32_t reference_acquisitions, imu_rejects, dt_rejects, nonfinite_rejects;
    uint32_t raw_rate_rejects, window_rate_rejects, faults, last_reason;
    uint32_t fault_latched, sample_rejected;
    float last_dt_s, raw_rate_dps, window_rate_dps, rejected_s;
} RemoteYawDiagnostics;

typedef struct {
    volatile RemoteYawDiagnostics diagnostic;
    float deltas[4], periods[4], last_chassis_heading;
    uint8_t initialized, index, count;
} RemoteYawContinuity;

/* Keep counters across stops; only explicit exit from remote stabilization
 * rearms a latched fault. Never carry motor integration across actual stops. */
static inline void RemoteYawContinuityReset(RemoteYawContinuity *state, uint8_t rearm)
{
    RemoteYawDiagnostics diagnostic = state->diagnostic;
    diagnostic.sample_rejected = 0;
    diagnostic.rejected_s = 0;
    if (rearm) diagnostic.fault_latched = 0;
    *state = (RemoteYawContinuity){.diagnostic = diagnostic};
}

static inline float RemoteYawContinuityFault(RemoteYawContinuity *state, RemoteYawReason reason)
{
    if (!state->diagnostic.fault_latched) ++state->diagnostic.faults;
    state->diagnostic.fault_latched = 1;
    state->diagnostic.last_reason = (uint32_t)reason;
    return 0;
}

/* RC only. The original navigation helper is deliberately left unchanged. */
static inline float RemoteYawHoldStep(CameraYawHold *hold, RemoteYawContinuity *state,
    uint8_t imu_valid, float camera_heading, float joint_heading, float input_step,
    float dt, float speed_limit)
{
    volatile RemoteYawDiagnostics *d = &state->diagnostic;
    d->last_dt_s = dt;
    d->sample_rejected = 0;
    if (d->fault_latched) return 0;
    if (!imu_valid) {
        ++d->imu_rejects;
        return RemoteYawContinuityFault(state, REMOTE_YAW_IMU_INVALID);
    }
    if (!isfinite(dt) || !(dt > 0 && dt <= CAMERA_YAW_IMU_TIMEOUT_MS * .001f)) {
        ++d->dt_rejects;
        return RemoteYawContinuityFault(state, REMOTE_YAW_BAD_DT);
    }
    if (!isfinite(camera_heading) || !isfinite(joint_heading) || !isfinite(input_step)) {
        ++d->nonfinite_rejects;
        return RemoteYawContinuityFault(state, REMOTE_YAW_NONFINITE);
    }
    const float chassis_heading = camera_heading - joint_heading;
    if (!state->initialized) {
        state->last_chassis_heading = chassis_heading;
        state->initialized = 1;
        hold->heading_target_deg = camera_heading;
        hold->last_chassis_heading_deg = chassis_heading;
        hold->tracking = 1;
        ++d->reference_acquisitions;
    }
    const float delta = chassis_heading - state->last_chassis_heading;
    state->last_chassis_heading = chassis_heading;
    d->raw_rate_dps = delta / dt;
    state->deltas[state->index] = delta;
    state->periods[state->index] = dt;
    state->index = (uint8_t)((state->index + 1u) % 4u);
    if (state->count < 4u) ++state->count;
    float delta_sum = 0, time_sum = 0;
    for (uint8_t i = 0; i < state->count; ++i) {
        delta_sum += state->deltas[i]; time_sum += state->periods[i];
    }
    d->window_rate_dps = delta_sum / time_sum;
    float rate = d->raw_rate_dps;
    d->last_reason = REMOTE_YAW_OK;
    if (fabsf(rate) > CAMERA_YAW_MAX_SAMPLE_RATE_DPS) {
        ++d->raw_rate_rejects;
        d->last_reason = REMOTE_YAW_RATE_SPIKE;
        if (state->count == 4u && fabsf(d->window_rate_dps) <= CAMERA_YAW_MAX_SAMPLE_RATE_DPS) {
            rate = d->window_rate_dps;
            d->rejected_s = 0;
        } else {
            ++d->window_rate_rejects;
            d->sample_rejected = 1;
            d->rejected_s += dt;
            /* One bad derivative never zeros the established counterspin.
             * Fresh IMU heading still closes position error during this sample. */
            rate = -hold->speed_feedforward_dps;
            if (d->rejected_s >= CAMERA_REMOTE_RATE_REJECT_STOP_S)
                return RemoteYawContinuityFault(state, REMOTE_YAW_RATE_PERSISTENT);
        }
    } else d->rejected_s = 0;
    hold->last_chassis_heading_deg = chassis_heading;
    hold->tracking = 1;
    if (fabsf(input_step) > .0001f)
        hold->heading_target_deg = fmaxf(camera_heading - GIMBAL_YAW_TARGET_LEAD_DEG,
            fminf(camera_heading + GIMBAL_YAW_TARGET_LEAD_DEG, hold->heading_target_deg));
    hold->heading_target_deg += input_step;
    hold->heading_error_deg = hold->heading_target_deg - camera_heading;
    hold->relative_target_deg = joint_heading + hold->heading_error_deg;
    const float budget = speed_limit - CAMERA_YAW_CORRECTION_RESERVE_DPS;
    const float desired_ff = fmaxf(-budget, fminf(budget, -rate));
    if (!d->sample_rejected)
        hold->speed_feedforward_dps += dt / (CAMERA_REMOTE_YAW_FEEDFORWARD_FILTER_S + dt) *
            (desired_ff - hold->speed_feedforward_dps);
    return -rate * dt;
}
#endif
