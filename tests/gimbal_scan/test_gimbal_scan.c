#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "gimbal_scan.h"

static void near(float a, float b) { assert(fabsf(a - b) < 0.0002f); }
static void step(GimbalScanState *s, GimbalScanInput *in, uint32_t now)
{
    const float old = s->requested_yaw_rate_degps;
    GimbalScanStep(s, in, now, 0.005f);
    if (s->scan_mode != GIMBAL_SCAN_FAULT && s->scan_mode != GIMBAL_SCAN_DISABLED &&
        !in->stop_requested && !in->link_blocked)
        assert(fabsf(s->requested_yaw_rate_degps - old) <= GIMBAL_SCAN_ACCEL_DPS2 * 0.005f + 0.0001f);
    assert(s->scan_mode <= 5 && s->aim_valid <= 1 && !(s->state_bits & ~15u));
    assert(isfinite(s->requested_yaw_rate_degps));
}

int main(void)
{
    GimbalScanState s = {0};
    GimbalScanInput in = {.enabled=1, .auto_requested=1, .ready=1, .angle_valid=1};
    for (uint32_t n=0; n<1400; n+=5) step(&s, &in, n);
    assert(s.scan_mode == GIMBAL_SCAN_SEARCH && (s.state_bits & 1));
    near(s.requested_yaw_rate_degps, 120);
    // SEARCH remains continuous across many revolutions of world heading.
    for (uint32_t n=1400; n<10000; n+=5) {
        in.aim_heading_deg = (float)n;
        step(&s, &in, n);
        near(s.requested_yaw_rate_degps, 120);
    }
    in.aim_heading_deg = 179;
    in.aim = (GimbalAimTarget){.seen=1, .valid=1, .sample_time_ms=10000,
        .yaw_world_deg=-179, .pitch_joint_deg=0};
    step(&s, &in, 10000);
    assert(s.scan_mode == GIMBAL_SCAN_TRACK && s.aim_valid);
    assert(s.requested_yaw_rate_degps > 0); // Short positive crossing of +/-180.
    in.manual_override=1; in.manual_rate_dps=-15;
    step(&s, &in, 10005);
    assert(s.scan_mode == GIMBAL_SCAN_MANUAL); // Human wins over a fresh lock.
    in.manual_override=0;
    step(&s, &in, 10010);
    assert(s.scan_mode == GIMBAL_SCAN_TRACK);
    step(&s, &in, 10105);
    assert(s.scan_mode == GIMBAL_SCAN_HOLD && !s.aim_valid && (s.state_bits & 8));
    step(&s, &in, 10500);
    assert(s.scan_mode == GIMBAL_SCAN_HOLD);
    step(&s, &in, 10605);
    assert(s.scan_mode == GIMBAL_SCAN_SEARCH);
    // Reacquisition during HOLD does not force a SEARCH pulse.
    in.aim.sample_time_ms=10610; in.aim.yaw_world_deg=90;
    step(&s, &in, 10610);
    assert(s.scan_mode == GIMBAL_SCAN_TRACK);
    in.aim.valid=0;
    step(&s, &in, 10615);
    assert(s.scan_mode == GIMBAL_SCAN_HOLD);
    in.aim.valid=1; in.aim.sample_time_ms=10620;
    step(&s, &in, 10620);
    assert(s.scan_mode == GIMBAL_SCAN_TRACK);
    in.stop_requested=1;
    step(&s, &in, 10625);
    assert(s.scan_mode == GIMBAL_SCAN_HOLD && !(s.state_bits & 1));
    in.stop_requested=0; in.faults=GIMBAL_SCAN_FAULT_YAW_FEEDBACK;
    step(&s, &in, 10630);
    assert(s.scan_mode == GIMBAL_SCAN_FAULT && s.requested_yaw_rate_degps == 0);
    in.faults=0;
    step(&s, &in, 10635);
    assert(s.scan_mode == GIMBAL_SCAN_FAULT); // Healthy CAN alone cannot restart.
    in.auto_requested=0;
    step(&s, &in, 10640);
    assert(s.scan_mode == GIMBAL_SCAN_MANUAL);
    in.auto_requested=1; in.aim.seen=0;
    step(&s, &in, 10645);
    assert(s.scan_mode == GIMBAL_SCAN_SEARCH);
    in.enabled=0; in.faults=GIMBAL_SCAN_FAULT_PAUSE;
    step(&s, &in, 10650);
    assert(s.scan_mode == GIMBAL_SCAN_DISABLED && s.requested_yaw_rate_degps == 0);
    in.enabled=1; in.auto_requested=0; in.faults=0;
    step(&s, &in, 10655);
    in.auto_requested=1;
    GimbalScanStep(&s, &in, 10660, 0.1f);
    assert(s.scan_mode == GIMBAL_SCAN_FAULT && (s.fault_mask & GIMBAL_SCAN_FAULT_TIMING));
    // Unsigned timestamp wrap and stale/NaN locks cannot hold TRACK forever.
    s=(GimbalScanState){0}; in.aim=(GimbalAimTarget){.seen=1,.valid=1,
        .sample_time_ms=UINT32_MAX-10u, .yaw_world_deg=10};
    step(&s, &in, 5);
    assert(s.aim_valid);
    in.aim.yaw_world_deg=NAN;
    step(&s, &in, 10);
    assert(!s.aim_valid && s.scan_mode == GIMBAL_SCAN_HOLD);
    uint8_t payload[22];
    s=(GimbalScanState){.sample_time_ms=0x11223344,.fault_mask=0x81,
        .requested_yaw_rate_degps=15,.state_bits=3,.scan_mode=1};
    GimbalScanPackFeedback(&s, 0x1234, 0x55667788, payload);
    const uint8_t expected[22]={0x34,0x12,0x88,0x77,0x66,0x55,0x44,0x33,0x22,0x11,
        1,0,3,0,0,0,0x70,0x41,0x81,0,0,0};
    assert(memcmp(payload,expected,22)==0);
    puts("PASS: production scan arbitration, continuous search, rate ramp, manual priority, fresh locks, loss hysteresis, pause/fault/rearm, wrap and exact 0x8004 payload.");
}
