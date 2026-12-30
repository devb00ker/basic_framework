#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "chassis_math.h"
#include "camera_yaw_hold.h"

static void near(float a, float b) { assert(isfinite(a) && fabsf(a-b) < 0.0001f); }
int main(void)
{
    const float nominal = ChassisRemoteSpinInput(77.5f,414.5f,0);
    // No fixed 70% ceiling or load governor; invalid feedback still stops spin.
    for (unsigned i=0;i<12000;++i) near(ChassisRemoteSpinInput(77.5f,414.5f,100),nominal);
    near(ChassisRemoteSpinInput(77.5f,414.5f,-1),0);
    near(ChassisRemoteSpinInput(77.5f,414.5f,NAN),0);
    near(ChassisRemoteSpinInput(77.5f,0,0),0);
    for (int sign=-1; sign<=1; sign+=2) {
        float ramp = 0;
        for (unsigned i=0; i<200; ++i)
            ramp = ChassisSpinSlew(ramp, sign*nominal, 1, 0.005f);
        near(ramp, sign*22000.0f);
        for (unsigned i=0; i<800; ++i)
            ramp = ChassisSpinSlew(ramp, sign*nominal, 1, 0.005f);
        near(ramp, sign*nominal);
        float next = ChassisSpinSlew(ramp, 0, 0, 0.005f);
        assert(fabsf(ramp-next) > CHASSIS_CAMERA_SPIN_ACCEL_SLEW*0.005f);
        assert(fabsf(next) < fabsf(ramp));
    }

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
    near(CameraYawBigFeedforward(-430, -90, -28.3f), -big_ff_limit);
    near(CameraYawBigFeedforward(430, 90, 28.3f), big_ff_limit);
    near(CameraYawBigFeedforward(-345.5612f,0,0),-345.5612f);
    near(CameraYawBigFeedforward(-345.5612f,-90,0),-435.5612f);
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
    for (int rate=-(int)big_ff_limit; rate<=(int)big_ff_limit; ++rate) {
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
    near(CameraYawBigFeedforwardWithLimit(-751.51f,-90,-10,GIMBAL_REMOTE_BIG_YAW_MAX_SPEED_DPS),-861.51f);
    near(CameraYawBigFeedforward(-751.51f,-90,-10),-460);
    CameraYawGroundFeedback feedback={0};
    near(CameraYawGroundFeedbackStep(&feedback,1,0,0,0,0.005f),0);
    near(CameraYawGroundFeedbackStep(&feedback,1,0,100,0,0.005f),35);
    near(CameraYawGroundFeedbackStep(&feedback,1,0,-100,0,0.005f),-35);
    CameraYawGroundFeedbackStep(&feedback,0,0,100,0,0.005f);
    assert(!feedback.valid && feedback.correction_dps==0 && feedback.measured_rate_dps==0);
    for (unsigned i=0;i<1000;++i)
        CameraYawGroundFeedbackStep(&feedback,1,(float)i*0.1f,0,20,0.005f);
    assert(fabsf(feedback.correction_dps)<0.001f); /* Do not oppose steady manual aim. */
    CameraYawGroundFeedbackStep(&feedback,1,NAN,0,0,0.005f);assert(!feedback.valid);
    CameraYawGroundFeedbackStep(&feedback,1,0,0,0,0.005f);
    CameraYawGroundFeedbackStep(&feedback,1,100,0,0,0.005f);assert(!feedback.valid);
    CameraYawGroundFeedbackStep(&feedback,1,0,0,0,0);assert(!feedback.valid);
    puts("PASS: wheel-derived spin, RC-only bounded ground PD/manual-rate tracking/reset, original navigation yaw math and joint endpoints.");
    return 0;
}
