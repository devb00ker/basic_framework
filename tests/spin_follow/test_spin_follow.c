#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "chassis_math.h"
#include "camera_yaw_hold.h"

static void near(float a, float b) { assert(isfinite(a) && fabsf(a-b) < 0.0001f); }
static void run_load(CameraSpinGovernor *s, float load, unsigned steps)
{
    for (unsigned i = 0; i < steps; ++i) {
        float scale = CameraSpinUpdate(s, load, 0.005f);
        assert(scale >= CHASSIS_CAMERA_SPIN_MIN_SCALE - 0.00001f);
        assert(scale <= CHASSIS_CAMERA_SPIN_MAX_SCALE + 0.00001f);
    }
}

int main(void)
{
    CameraSpinGovernor spin = {0};
    // A stable spin must hold its target for a minute, not creep toward a speed
    // that triggers overload and then repeatedly decelerate.
    run_load(&spin, 0.7f, 12000);
    near(spin.scale, CHASSIS_CAMERA_SPIN_START_SCALE);
    // Reproduce the second capture: 62% command and 93--94% load must recover
    // after the dwell, rather than remain trapped below the nominal target.
    CameraSpinGovernor stuck = {.scale=0.62f, .filtered_load=0.94f};
    run_load(&stuck, 0.94f, 100);
    near(stuck.scale, 0.62f);
    run_load(&stuck, 0.94f, 600);
    near(stuck.scale, CHASSIS_CAMERA_SPIN_MAX_SCALE);
    CameraSpinGovernor deadband = {.scale=0.62f, .filtered_load=0.99f};
    run_load(&deadband, 0.99f, 1000);
    near(deadband.scale, 0.62f);
    assert(!deadband.reducing);

    // Full nominal command is unchanged; only startup acceleration is gentler.
    const float nominal = 31667.0f * CHASSIS_CAMERA_SPIN_START_SCALE;
    for (int sign=-1; sign<=1; sign+=2) {
        float ramp = 0;
        for (unsigned i=0; i<200; ++i)
            ramp = ChassisSpinSlew(ramp, sign*nominal, 1, 0.005f);
        near(ramp, sign*11000.0f);
        for (unsigned i=0; i<210; ++i)
            ramp = ChassisSpinSlew(ramp, sign*nominal, 1, 0.005f);
        near(ramp, sign*nominal);
        float next = ChassisSpinSlew(ramp, 0, 0, 0.005f);
        assert(fabsf(ramp-next) > CHASSIS_CAMERA_SPIN_ACCEL_SLEW*0.005f);
        assert(fabsf(next) < fabsf(ramp));
    }
    assert(!spin.reducing);

    // The measured 9.82-degree error is 1.403 times its reference. A SHORT
    // excursion of that magnitude is rejected; persistence still reduces spin.
    for (unsigned pulse = 0; pulse < 8; ++pulse) {
        run_load(&spin, 9.82f / 7.0f, 30);
        run_load(&spin, 0.7f, 600);
        near(spin.scale, CHASSIS_CAMERA_SPIN_START_SCALE);
    }
    run_load(&spin, 1.2f, 400);
    assert(spin.scale < CHASSIS_CAMERA_SPIN_START_SCALE);
    assert(spin.reducing);
    run_load(&spin, 1.2f, 2000);
    near(spin.scale, CHASSIS_CAMERA_SPIN_MIN_SCALE);
    float reduced = spin.scale;
    run_load(&spin, 0.7f, 50);
    assert(spin.scale <= reduced + 0.0001f); // No immediate recovery.
    run_load(&spin, 0.7f, 1600);
    near(spin.scale, CHASSIS_CAMERA_SPIN_START_SCALE);
    // A large raw excursion must not wait for filtering/dwell.
    float before = spin.scale;
    CameraSpinUpdate(&spin, 1.6f, 0.005f);
    assert(spin.reducing && spin.scale < before);
    near(CameraSpinUpdate(&spin, -1.0f, 0.005f), 0.0f);
    near(CameraSpinUpdate(&spin, NAN, 0.005f), 0.0f);
    near(CameraSpinUpdate(&spin, 0.7f, 0.0f), 0.0f);
    near(CameraSpinUpdate(&spin, 0.7f, NAN), 0.0f);

    // Replay representative measured big-axis lag and overrun: the residual
    // gives the small axis exactly the velocity missing from world pointing.
    const float chassis_rate[] = {161.77f, 203.51f, 209.58f, -170.0f};
    const float big_rate[] = {-150.13f, -299.95f, -210.0f, 155.0f};
    for (unsigned i=0; i<4; ++i) {
        float ff = CameraYawSmallResidual(0, -chassis_rate[i], big_rate[i]);
        assert(fabsf(ff) <= CAMERA_SMALL_YAW_RESIDUAL_MAX_DPS);
        if (fabsf(chassis_rate[i] + big_rate[i]) <= CAMERA_SMALL_YAW_RESIDUAL_MAX_DPS)
            near(chassis_rate[i] + big_rate[i] + ff, 0.0f);
    }
    near(CameraYawSmallResidual(45, -180, -180), 45);
    near(CameraYawSmallResidual(-45, 180, 180), -45);
    near(CameraYawSmallResidual(0, -230, 0), -CAMERA_SMALL_YAW_RESIDUAL_MAX_DPS);
    near(CameraYawBigFeedforward(-170, 0, -12), -194);
    near(CameraYawBigFeedforward(170, 0, 12), 194);
    near(CameraYawBigFeedforward(-170, 45, 0), -125);
    const float big_ff_limit = GIMBAL_BIG_YAW_MAX_SPEED_DPS - CAMERA_YAW_CORRECTION_RESERVE_DPS;
    near(CameraYawBigFeedforward(-230, -90, -28.3f), -big_ff_limit);
    near(CameraYawBigFeedforward(230, 90, 28.3f), big_ff_limit);
    // Latest capture: -198.19 dps counterspin and a joint near its CW end.
    // The old 230 dps budget clipped this; leave room for the full recenter.
    near(CameraYawBigFeedforward(-198.19f, 0, -28.95f), -248.19f);
    near(CameraYawBigFeedforward(198.19f, 0, 28.95f), 248.19f);
    CameraYawHold hold = {0};
    for (unsigned i=0; i<1000; ++i) {
        CameraYawHoldStep(&hold, 1, 0, -(float)i*0.005f*400, 0, 0.005f);
        assert(hold.tracking);
        assert(fabsf(hold.speed_feedforward_dps) <= big_ff_limit);
    }
    CameraYawHoldStep(&hold, 0, 0, 0, 0, 0.005f);
    assert(!hold.tracking && hold.speed_feedforward_dps == 0);
    for (int rate=-260; rate<=260; ++rate) {
        float correction = GIMBAL_BIG_YAW_MAX_SPEED_DPS-fabsf((float)rate);
        assert(fabsf(rate+correction) <= GIMBAL_BIG_YAW_MAX_SPEED_DPS);
        assert(fabsf(rate-correction) <= GIMBAL_BIG_YAW_MAX_SPEED_DPS);
    }
    // Idealized paired-axis regression with a delayed big-axis velocity. A
    // displaced small joint must unload without rotating the combined aim.
    for (int sign=-1; sign<=1; sign+=2) {
        float small_position = sign*10.0f, big_velocity = -sign*170.0f;
        for (unsigned i=0; i<600; ++i) {
            float big_ff = CameraYawBigFeedforward(-sign*170.0f, 0, small_position);
            float correction_budget = GIMBAL_BIG_YAW_MAX_SPEED_DPS-fabsf(big_ff);
            assert(correction_budget >= CAMERA_YAW_CORRECTION_RESERVE_DPS-0.0001f);
            big_velocity += 0.1f*(big_ff-big_velocity);
            float small_velocity = CameraYawSmallResidual(0, -sign*170.0f, big_velocity);
            near(sign*170.0f+big_velocity+small_velocity, 0);
            small_position += small_velocity*0.005f;
        }
        assert(fabsf(small_position) < 0.3f);
    }
    // Soft endpoints: outward compensation is zero, inward recovery is allowed.
    const float lower = (1769-2472)*360.0f/8192.0f;
    const float upper = (2841-2472)*360.0f/8192.0f;
    near(CameraYawLimitSmallRate(-50, lower, lower, upper), 0);
    near(CameraYawLimitSmallRate(50, upper, lower, upper), 0);
    near(CameraYawLimitSmallRate(50, lower-1, lower, upper), 50);
    near(CameraYawLimitSmallRate(-50, upper+1, lower, upper), -50);
    near(CameraYawLimitSmallRate(-50, lower+1.5f, lower, upper), -25);
    for (int rate=-80; rate<=80; ++rate) {
        float correction = GIMBAL_SMALL_YAW_MAX_SPEED_DPS-fabsf((float)rate);
        assert(fabsf(rate+correction) <= GIMBAL_SMALL_YAW_MAX_SPEED_DPS);
        assert(fabsf(rate-correction) <= GIMBAL_SMALL_YAW_MAX_SPEED_DPS);
    }
    puts("PASS: fixed target, 62%/94%-load recovery, startup ramp, overload protection, paired-axis recentering, velocity budgets and soft endpoints.");
    return 0;
}
