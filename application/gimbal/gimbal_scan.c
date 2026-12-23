#include "gimbal_scan.h"
#include <math.h>
#include <string.h>

static float Clamp(float x, float lo, float hi)
{
    return fmaxf(lo, fminf(hi, x));
}

void GimbalScanStep(GimbalScanState *s, const GimbalScanInput *in,
                    uint32_t now, float dt)
{
    const uint8_t fresh = in->aim.seen &&
        (uint32_t)(now - in->aim.sample_time_ms) <= GIMBAL_AIM_TIMEOUT_MS;
    const uint8_t aim_valid = fresh && in->aim.valid &&
        isfinite(in->aim.yaw_world_deg) && isfinite(in->aim.pitch_joint_deg);
    const uint8_t timing_valid = isfinite(dt) && dt > 0.0f && dt <= 0.02f;
    uint32_t faults = in->faults;
    if (aim_valid && !isfinite(in->aim_heading_deg))
        faults |= GIMBAL_SCAN_FAULT_IMU;
    float desired_rate = 0.0f;
    s->sample_time_ms = now;
    s->aim_valid = aim_valid;
    s->state_bits = (in->angle_valid ? 2u : 0u) |
        (in->aim.seen && !fresh ? 8u : 0u);
    if (!in->auto_requested) {
        s->fault_latched = 0u;
        s->recovery_timing = 0u;
    }
    if (in->enabled && in->ready && !timing_valid)
        faults |= GIMBAL_SCAN_FAULT_TIMING;
    if (in->auto_requested && (!in->enabled || in->link_blocked)) {
        s->fault_latched=1u;
        s->recovery_timing=0u;
    }
    if (in->auto_requested && faults) {
        s->fault_latched = 1u;
        s->recovery_timing = 0u;
    }
    /* Qualify sensor health before homing too; requiring ACTIVE here would
     * deadlock a cold boot whose first CAN frames arrived after enable. */
    if (s->fault_latched && !faults && in->enabled && !in->link_blocked) {
        if (!s->recovery_timing) { s->recovery_timing=1u;s->recovery_since_ms=now; }
        if ((uint32_t)(now-s->recovery_since_ms)>=GIMBAL_SCAN_RECOVERY_MS) {
            s->fault_latched=s->recovery_timing=0u;
            s->requested_yaw_rate_degps=0.0f;
        }
    } else if (s->fault_latched)
        s->recovery_timing=0u;
    if (in->auto_requested && s->fault_latched)
        faults |= GIMBAL_SCAN_FAULT_REARM;
    s->fault_mask = faults | (in->link_blocked ? GIMBAL_SCAN_FAULT_LINK : 0u);

    if (!in->enabled) {
        s->scan_mode = faults && !(faults & GIMBAL_SCAN_FAULT_PAUSE) ?
            GIMBAL_SCAN_FAULT : GIMBAL_SCAN_DISABLED;
        s->requested_yaw_rate_degps = 0.0f; /* Emergency stop bypasses the ramp. */
        s->lost_pending = 0u;
        return;
    }
    if (faults) {
        s->scan_mode = GIMBAL_SCAN_FAULT;
        s->requested_yaw_rate_degps = 0.0f;
        s->lost_pending = 0u;
        return;
    }
    if (in->link_blocked || in->stop_requested) {
        s->scan_mode=GIMBAL_SCAN_HOLD;
        s->requested_yaw_rate_degps=0.0f;
        s->lost_pending=0u;
        return;
    }
    if (!in->ready) {
        s->scan_mode = GIMBAL_SCAN_HOLD;
        s->lost_pending = 0u;
    } else if (in->manual_override || !in->auto_requested) {
        s->scan_mode = GIMBAL_SCAN_MANUAL;
        desired_rate = Clamp(in->manual_rate_dps, -GIMBAL_TRACK_MAX_RATE_DPS,
                             GIMBAL_TRACK_MAX_RATE_DPS);
        s->lost_pending = 0u;
    } else {
        s->state_bits |= 1u;
        if (aim_valid) {
            s->scan_mode = GIMBAL_SCAN_TRACK;
            s->lost_pending = 0u;
            const float error = remainderf(in->aim.yaw_world_deg - in->aim_heading_deg, 360.0f);
            desired_rate = Clamp(GIMBAL_TRACK_KP * error,
                                 -GIMBAL_TRACK_MAX_RATE_DPS, GIMBAL_TRACK_MAX_RATE_DPS);
        } else {
            if (s->scan_mode == GIMBAL_SCAN_TRACK && !s->lost_pending) {
                s->lost_since_ms = now;
                s->lost_pending = 1u;
            }
            if (s->lost_pending && (uint32_t)(now - s->lost_since_ms) < GIMBAL_LOST_HOLD_MS)
                s->scan_mode = GIMBAL_SCAN_HOLD;
            else {
                s->lost_pending = 0u;
                s->scan_mode = GIMBAL_SCAN_SEARCH;
                desired_rate = GIMBAL_SEARCH_RATE_DPS;
            }
        }
    }
    /* An explicit loss uses HOLD, never extrapolation of an old target. */
    if (timing_valid) {
        const float step = GIMBAL_SCAN_ACCEL_DPS2 * dt;
        s->requested_yaw_rate_degps += Clamp(desired_rate - s->requested_yaw_rate_degps,
                                            -step, step);
    } else
        s->requested_yaw_rate_degps = 0.0f;
}

static void U16(uint8_t *p, uint16_t x) { p[0] = (uint8_t)x; p[1] = (uint8_t)(x >> 8); }
static void U32(uint8_t *p, uint32_t x)
{
    for (unsigned i = 0; i < 4; ++i) p[i] = (uint8_t)(x >> (8u * i));
}

void GimbalScanPackFeedback(const GimbalScanState *s, uint16_t seq,
                           uint32_t sender_time_ms, uint8_t p[22])
{
    uint32_t rate_bits;
    const float rate = isfinite(s->requested_yaw_rate_degps) ? s->requested_yaw_rate_degps : 0.0f;
    memcpy(&rate_bits, &rate, sizeof(rate_bits));
    U16(p, seq);
    U32(p + 2, sender_time_ms);
    U32(p + 6, s->sample_time_ms);
    p[10] = s->scan_mode;
    p[11] = s->aim_valid;
    U16(p + 12, s->state_bits);
    U32(p + 14, rate_bits);
    U32(p + 18, s->fault_mask);
}
