#include "gimbal.h"
#include "bsp_log.h"
#include "big_yaw_speed_control.h"
#include "camera_yaw_hold.h"
#include "remote_yaw_continuity.h"
#include "daemon.h"
#include "dji_motor.h"
#include "gimbal_tuning.h"
#include "ins_task.h"
#include "message_center.h"
#include "robot_def.h"
#include "chassis_math.h"

static GimbalAimTarget aim_target;
static GimbalAimTarget control_aim;
static GimbalScanState scan_state;
static uint8_t scan_owned_yaw;
static uint8_t scan_imu_sample_valid;
static float scan_last_imu_heading, scan_last_joint_heading;

typedef enum { PITCH_WAIT_FEEDBACK = 0, PITCH_HOMING, PITCH_ACTIVE, PITCH_HARD_RANGE_FAULT,
               PITCH_HOME_TIMEOUT_FAULT } PitchState;
static DJIMotorInstance *pitch_motor;
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;
static PitchState pitch_state;
static uint8_t pitch_homed;
static float pitch_target_deg; // Joint angle: muzzle up is positive.
static float pitch_position_deg;
static float pitch_horizon_total_deg;
static float last_pitch_command_deg;
static uint32_t last_status_tick;
static float pitch_lift_feedforward;
static uint32_t pitch_home_start_tick;
static uint8_t pitch_manual_moving;
static float pitch_input_idle_s;
static int8_t pitch_manual_direction;

static int16_t GimbalWrappedEncoderDelta(uint16_t ecd, uint16_t reference)
{
    int32_t delta = (int32_t)ecd - (int32_t)reference;
    if (delta > 4096) delta -= 8192;
    else if (delta < -4096) delta += 8192;
    return (int16_t)delta;
}

static float ClampFloat(float value, float lower, float upper)
{
    if (value < lower) return lower;
    if (value > upper) return upper;
    return value;
}

static int16_t WrappedEncoderDelta(uint16_t ecd, uint16_t reference)
{
    int32_t delta = (int32_t)ecd - (int32_t)reference;
    if (delta > 4096) delta -= 8192;
    else if (delta < -4096) delta += 8192;
    return (int16_t)delta;
}

static uint8_t PitchFeedbackValid(void)
{
    return (uint8_t)(pitch_motor->feed_cnt != 0u && DaemonIsOnline(pitch_motor->daemon) &&
        (uint32_t)(HAL_GetTick() - pitch_motor->last_feedback_ms) <= GIMBAL_SCAN_FEEDBACK_TIMEOUT_MS);
}

static uint8_t PitchWithinHardRange(void)
{
    const int32_t ecd = pitch_motor->measure.ecd;
    return (uint8_t)(ecd >= (int32_t)PITCH_UP_HARD_ECD - PITCH_HARD_LIMIT_TOLERANCE_COUNTS &&
                     ecd <= (int32_t)PITCH_DOWN_HARD_ECD + PITCH_HARD_LIMIT_TOLERANCE_COUNTS);
}

static void InitPitchAxis(void)
{
    Motor_Init_Config_s config = {0};
    config.can_init_config.can_handle = &hcan2;
    config.can_init_config.tx_id = 6u;
    config.motor_type = GM6020;
    config.controller_param_init_config.angle_PID.Kp = GIMBAL_PITCH_ANGLE_KP;
    config.controller_param_init_config.angle_PID.DeadBand = 0.15f;
    config.controller_param_init_config.angle_PID.MaxOut = GIMBAL_PITCH_MAX_SPEED_DPS;
    config.controller_param_init_config.speed_PID.Kp = GIMBAL_PITCH_SPEED_KP;
    // Enable integration only when this axis is enabled. The common DJI task
    // also calculates PID for stopped motors, so disable must freeze/reset I.
    config.controller_param_init_config.speed_PID.Ki = 0.0f;
    config.controller_param_init_config.speed_PID.IntegralLimit = GIMBAL_PITCH_SPEED_INTEGRAL_LIMIT;
    config.controller_param_init_config.speed_PID.Improve = PID_Integral_Limit | PID_OutputFilter;
    config.controller_param_init_config.speed_PID.Output_LPF_RC = GIMBAL_PITCH_OUTPUT_FILTER_RC_S;
    config.controller_param_init_config.speed_PID.MaxOut =
        GIMBAL_PITCH_CURRENT_LIMIT - fabsf(GIMBAL_PITCH_LIFT_FEEDFORWARD);
    config.controller_param_init_config.current_feedforward_ptr = &pitch_lift_feedforward;
    config.controller_setting_init_config.feedforward_flag = CURRENT_FEEDFORWARD;
    config.controller_setting_init_config.angle_feedback_source = MOTOR_FEED;
    config.controller_setting_init_config.speed_feedback_source = MOTOR_FEED;
    config.controller_setting_init_config.outer_loop_type = ANGLE_LOOP;
    config.controller_setting_init_config.close_loop_type = ANGLE_LOOP | SPEED_LOOP;
    // Both PID loops use native encoder coordinates. Upward joint commands
    // become decreasing encoder targets; do not reverse the output again.
    config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    config.controller_setting_init_config.feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL;
    pitch_motor = DJIMotorInit(&config);
    DJIMotorStop(pitch_motor);
}

static void StopPitchAxis(void)
{
    DJIMotorStop(pitch_motor);
    pitch_manual_direction = 0;
    PIDInstance *speed = &pitch_motor->motor_controller.speed_PID;
    speed->Improve &= ~PID_HoldIntegralOutput;
    pitch_lift_feedforward = 0.0f;
    speed->Ki = 0.0f;
    speed->Iout = speed->ITerm = speed->Last_ITerm = 0.0f;
    speed->Output = speed->Last_Output = 0.0f;
}

static void BeginPitchControl(void)
{
    // Rebase to the present encoder position. A reboot requires homing once;
    // after that, re-enabling holds position instead of unexpectedly homing again.
    pitch_horizon_total_deg = pitch_motor->measure.total_angle + pitch_position_deg;
    pitch_target_deg = pitch_homed ? pitch_position_deg : 0.0f;
    last_pitch_command_deg = gimbal_cmd_recv.pitch;
    pitch_motor->motor_controller.angle_PID.MaxOut = pitch_homed ? GIMBAL_PITCH_MAX_SPEED_DPS :
                                                                GIMBAL_PITCH_HOME_MAX_SPEED_DPS;
    DJIMotorSetRef(pitch_motor, pitch_horizon_total_deg - pitch_target_deg);
    pitch_state = pitch_homed ? PITCH_ACTIVE : PITCH_HOMING;
    pitch_manual_moving = 0u;
    pitch_manual_direction = 0;
    pitch_input_idle_s = 0.0f;
    pitch_home_start_tick = HAL_GetTick();
    pitch_motor->motor_controller.speed_PID.Ki = GIMBAL_PITCH_SPEED_KI;
    DJIMotorEnable(pitch_motor);
}

static void RunPitchHoming(void)
{
    pitch_target_deg = 0.0f;
    DJIMotorSetRef(pitch_motor, pitch_horizon_total_deg);
    DJIMotorEnable(pitch_motor);
    // As with small yaw, entering the angle window immediately enables control.
    if (pitch_position_deg >= -PITCH_HOME_TOLERANCE_DEG &&
        pitch_position_deg <= PITCH_HOME_TOLERANCE_DEG)
    {
        pitch_homed = 1u;
        pitch_state = PITCH_ACTIVE;
        last_pitch_command_deg = gimbal_cmd_recv.pitch;
        pitch_motor->motor_controller.angle_PID.MaxOut = GIMBAL_PITCH_MAX_SPEED_DPS;
        LOGINFO("[pitch-test] horizontal position reached; remote control enabled, ecd=%u",
                (unsigned)pitch_motor->measure.ecd);
    }
}

static void RunPitchControl(float dt, uint8_t remote_load_profile)
{
    if (gimbal_cmd_recv.navigation_hold_zero)
    {
        pitch_target_deg = 0.0f;
        last_pitch_command_deg = gimbal_cmd_recv.pitch;
        pitch_manual_moving = 0u;
        pitch_input_idle_s = 0.0f;
        DJIMotorSetRef(pitch_motor, pitch_horizon_total_deg);
        DJIMotorEnable(pitch_motor);
        return;
    }
    const float delta = gimbal_cmd_recv.pitch - last_pitch_command_deg;
    const float step = ClampFloat(delta, -GIMBAL_MANUAL_PITCH_RATE_DPS * dt,
                                  GIMBAL_MANUAL_PITCH_RATE_DPS * dt);
    const float lower = (float)WrappedEncoderDelta(PITCH_HORIZON_ECD,
        remote_load_profile ? PITCH_REMOTE_DOWN_SOFT_ECD : PITCH_DOWN_SOFT_ECD) *
                        GIMBAL_ENCODER_DEG_PER_COUNT;
    const float upper = (float)WrappedEncoderDelta(PITCH_HORIZON_ECD,
        remote_load_profile ? PITCH_REMOTE_UP_SOFT_ECD : PITCH_UP_SOFT_ECD) *
                        GIMBAL_ENCODER_DEG_PER_COUNT;
    last_pitch_command_deg = gimbal_cmd_recv.pitch;
    if (scan_state.scan_mode == GIMBAL_SCAN_TRACK && scan_state.aim_valid)
    {
        const float desired = ClampFloat(control_aim.pitch_joint_deg, lower, upper);
        pitch_target_deg += ClampFloat(desired - pitch_target_deg,
            -GIMBAL_MANUAL_PITCH_RATE_DPS * dt, GIMBAL_MANUAL_PITCH_RATE_DPS * dt);
        pitch_manual_moving = 0u;
        pitch_input_idle_s = 0.0f;
        DJIMotorSetRef(pitch_motor, pitch_horizon_total_deg - pitch_target_deg);
        DJIMotorEnable(pitch_motor);
        return;
    }
    if (fabsf(step) > 0.0001f)
    {
        if (remote_load_profile && fabsf(step) >= GIMBAL_REMOTE_PITCH_REVERSAL_MIN_STEP_DEG)
        {
            const int8_t direction = step > 0.0f ? 1 : -1;
            PIDInstance *speed = &pitch_motor->motor_controller.speed_PID;
            /* Joint-up is encoder-negative. Trim only the stored I opposing
             * an actual stick reversal; retain supporting I and same-direction
             * endpoint braking. Keep the output filter continuous. */
            if (direction != pitch_manual_direction &&
                speed->Iout * (float)direction > 0.0f)
            {
                speed->Iout = ClampFloat(speed->Iout,
                    -GIMBAL_REMOTE_PITCH_REVERSAL_INTEGRAL_LIMIT,
                     GIMBAL_REMOTE_PITCH_REVERSAL_INTEGRAL_LIMIT);
                speed->ITerm = speed->Last_ITerm = 0.0f;
            }
            pitch_manual_direction = direction;
        }
        pitch_manual_moving = 1u;
        pitch_input_idle_s = 0.0f;
        // Bound following error so a held stick cannot build a long catch-up.
        pitch_target_deg = ClampFloat(pitch_target_deg,
                                      pitch_position_deg - GIMBAL_PITCH_TARGET_LEAD_DEG,
                                      pitch_position_deg + GIMBAL_PITCH_TARGET_LEAD_DEG);
    }
    else if (pitch_manual_moving)
    {
        pitch_input_idle_s += dt;
        if (pitch_input_idle_s >= GIMBAL_PITCH_RELEASE_DELAY_S)
        {
            // Zero position error requests zero speed; keep the load-support I
            // term so braking does not remove the torque supporting the muzzle.
            const uint8_t near_lower = fabsf(pitch_target_deg - lower) <=
                GIMBAL_REMOTE_PITCH_ENDPOINT_TARGET_TOLERANCE_DEG;
            const uint8_t near_upper = fabsf(pitch_target_deg - upper) <=
                GIMBAL_REMOTE_PITCH_ENDPOINT_TARGET_TOLERANCE_DEG;
            const float endpoint = near_lower ? lower : upper;
            const uint8_t finish_endpoint = remote_load_profile && (near_lower || near_upper) &&
                fabsf(endpoint - pitch_position_deg) <=
                    GIMBAL_REMOTE_PITCH_ENDPOINT_FINISH_WINDOW_DEG;
            if (finish_endpoint)
                pitch_target_deg = endpoint;
            else
                pitch_target_deg = remote_load_profile ? ClampFloat(pitch_position_deg, lower, upper) :
                                                        pitch_position_deg;
            pitch_manual_moving = 0u;
            LOGINFO("[pitch-test] stick released; hold current ecd=%u speed_cdps=%d",
                    (unsigned)pitch_motor->measure.ecd, (int)(pitch_motor->measure.speed_aps * 100.0f));
        }
    }
    // Outside the soft range at startup: hold and only accept inward commands.
    // Consume blocked input to allow immediate reversal at a limit.
    if (pitch_target_deg < lower)
    {
        if (step > 0.0f)
            pitch_target_deg = ClampFloat(pitch_target_deg + step, pitch_target_deg, upper);
    }
    else if (pitch_target_deg > upper)
    {
        if (step < 0.0f)
            pitch_target_deg = ClampFloat(pitch_target_deg + step, lower, pitch_target_deg);
    }
    else
        pitch_target_deg = ClampFloat(pitch_target_deg + step, lower, upper);
    DJIMotorSetRef(pitch_motor, pitch_horizon_total_deg - pitch_target_deg);
    DJIMotorEnable(pitch_motor);
}

static void PitchTask(float dt, const Gimbal_Ctrl_Cmd_s *cmd)
{
    const uint32_t now = HAL_GetTick();
    gimbal_cmd_recv = *cmd;
    /* Select before BeginPitchControl so the heavier RC load is supported
     * during reset/startup homing too, not only after homing has succeeded. */
    const uint8_t remote_load_profile = !gimbal_cmd_recv.scan_auto_requested &&
        (gimbal_cmd_recv.gimbal_mode == GIMBAL_GYRO_MODE ||
         gimbal_cmd_recv.gimbal_mode == GIMBAL_AIM_MODE);
    if (!remote_load_profile) pitch_manual_direction = 0;
    PIDInstance *pitch_speed = &pitch_motor->motor_controller.speed_PID;
    if (remote_load_profile) pitch_speed->Improve |= PID_HoldIntegralOutput;
    else pitch_speed->Improve &= ~PID_HoldIntegralOutput;
    pitch_speed->Kp = remote_load_profile ?
        (pitch_homed ? GIMBAL_REMOTE_PITCH_SPEED_KP : GIMBAL_REMOTE_PITCH_HOME_SPEED_KP) :
        GIMBAL_PITCH_SPEED_KP;
    pitch_speed->IntegralLimit = remote_load_profile ?
        (pitch_homed ? GIMBAL_REMOTE_PITCH_SPEED_INTEGRAL_LIMIT : GIMBAL_REMOTE_PITCH_HOME_INTEGRAL_LIMIT) :
        GIMBAL_PITCH_SPEED_INTEGRAL_LIMIT;
    pitch_motor->motor_controller.angle_PID.Kp = remote_load_profile && pitch_homed ?
        GIMBAL_REMOTE_PITCH_ANGLE_KP : GIMBAL_PITCH_ANGLE_KP;
    /* Returning to the original profile must not carry a larger stored I. */
    pitch_speed->Iout = ClampFloat(pitch_speed->Iout, -pitch_speed->IntegralLimit,
                                   pitch_speed->IntegralLimit);
    pitch_position_deg = (float)WrappedEncoderDelta(PITCH_HORIZON_ECD, pitch_motor->measure.ecd) *
                         GIMBAL_ENCODER_DEG_PER_COUNT;
    if ((uint32_t)(now - last_status_tick) >= 1000u)
    {
        last_status_tick = now;
        LOGINFO("[pitch-test] mode=%d state=%d fb=%d enable=%d ecd=%u pos_cdeg=%d target_cdeg=%d speed_cdps=%d input_cdeg=%d output=%d feedback_current=%d temp=%u ff=%d iout=%d",
                (int)gimbal_cmd_recv.gimbal_mode, (int)pitch_state,
                PitchFeedbackValid(), (int)pitch_motor->stop_flag,
                (unsigned)pitch_motor->measure.ecd, (int)(pitch_position_deg * 100.0f),
                (int)(pitch_target_deg * 100.0f), (int)(pitch_motor->measure.speed_aps * 100.0f),
                (int)(gimbal_cmd_recv.pitch * 100.0f),
                (int)pitch_motor->motor_controller.speed_PID.Output,
                (int)pitch_motor->measure.real_current, (unsigned)pitch_motor->measure.temperature,
                (int)pitch_lift_feedforward, (int)pitch_motor->motor_controller.speed_PID.Iout);
    }
    if (!PitchFeedbackValid() || (gimbal_cmd_recv.gimbal_mode != GIMBAL_GYRO_MODE &&
                                  gimbal_cmd_recv.gimbal_mode != GIMBAL_AIM_MODE))
    {
        StopPitchAxis();
        if (pitch_state != PITCH_HARD_RANGE_FAULT && pitch_state != PITCH_HOME_TIMEOUT_FAULT)
            pitch_state = PITCH_WAIT_FEEDBACK;
    }
    else if (pitch_state == PITCH_HARD_RANGE_FAULT || pitch_state == PITCH_HOME_TIMEOUT_FAULT)
        StopPitchAxis();
    else if (!PitchWithinHardRange())
    {
        StopPitchAxis();
        pitch_state = PITCH_HARD_RANGE_FAULT;
        LOGERROR("[pitch-test] encoder outside calibrated hard range; output disabled");
    }
    else if (pitch_state == PITCH_WAIT_FEEDBACK)
        BeginPitchControl();
    else if (pitch_state == PITCH_HOMING)
    {
        RunPitchHoming();
        if (pitch_state == PITCH_HOMING && (uint32_t)(now - pitch_home_start_tick) >= PITCH_HOME_TIMEOUT_MS)
        {
            StopPitchAxis();
            pitch_state = PITCH_HOME_TIMEOUT_FAULT;
            LOGERROR("[pitch-test] homing timeout; pitch stopped until board reset");
        }
    }
    else
        RunPitchControl(dt, remote_load_profile);
    if (pitch_motor->stop_flag == MOTOR_ENALBED)
    {
        pitch_speed->Ki = remote_load_profile ?
            (pitch_homed ? GIMBAL_REMOTE_PITCH_SPEED_KI : GIMBAL_REMOTE_PITCH_HOME_SPEED_KI) :
            GIMBAL_PITCH_SPEED_KI;
        // Reduce the upward bias when the target is below the muzzle. Blend
        // near the target so lowering is possible without a sudden force step.
        const float lower_blend = ClampFloat((pitch_position_deg - pitch_target_deg) /
                                             GIMBAL_PITCH_LOWER_BLEND_DEG, 0.0f, 1.0f);
        const float desired_ff = GIMBAL_PITCH_LIFT_FEEDFORWARD + lower_blend *
                                 (GIMBAL_PITCH_LOWER_FEEDFORWARD - GIMBAL_PITCH_LIFT_FEEDFORWARD);
        const float slew = (pitch_state == PITCH_ACTIVE ? GIMBAL_PITCH_ACTIVE_FF_SLEW_PER_S :
                                                         GIMBAL_PITCH_FEEDFORWARD_SLEW_PER_S) * dt;
        pitch_lift_feedforward += ClampFloat(desired_ff - pitch_lift_feedforward,
                                            -slew, slew);
    }
}
#include <math.h>

typedef enum { YAW_WAIT = 0, YAW_HOME, YAW_ACTIVE, YAW_FAULT } YawState;
static DJIMotorInstance *big_yaw, *small_yaw;
static attitude_t *yaw_imu;
static Publisher_t *yaw_pub;
static Subscriber_t *yaw_sub;
static Gimbal_Ctrl_Cmd_s yaw_cmd;
static Gimbal_Upload_Data_s yaw_feedback;
static YawState yaw_state;
static uint8_t yaw_homed;
static float small_zero_total, small_position;
static float big_target, small_target, total_target, last_yaw_input;
static float soft_min, soft_max;
static uint32_t yaw_tick, yaw_log_tick;
static uint8_t yaw_manual_moving;
static float yaw_input_idle_s, yaw_brake_remaining_s;
static CameraYawHold camera_yaw_hold;
static RemoteYawContinuity remote_yaw_continuity;
static float big_spin_speed_ff;
static float small_spin_speed_ff;
static volatile GimbalNavigationDiagnostics nav_diag;
static uint8_t nav_hold_acquired;
static uint8_t nav_big_hold_fault_latched;
static uint32_t nav_big_violation_start_ms;
static uint8_t big_angle_fault;
static uint8_t big_sample_seen;
static uint16_t big_last_ecd;
static uint16_t big_reference_epoch = 1u;
static uint32_t big_last_sample_ms;

static float YawClamp(float x, float lo, float hi)
{
    return fminf(hi, fmaxf(lo, x));
}

static int32_t SmallDelta(void)
{
    int32_t d = (int32_t)small_yaw->measure.ecd - (int32_t)SMALL_YAW_ZERO_ECD;
    if (d > 4096) d -= 8192;
    else if (d < -4096) d += 8192;
    return d;
}

static float BigZeroTarget(void)
{
    const int16_t error = GimbalWrappedEncoderDelta(big_yaw->measure.ecd, YAW_CHASSIS_ALIGN_ECD);
    return big_yaw->measure.total_angle - (float)error * GIMBAL_ENCODER_DEG_PER_COUNT;
}

static uint8_t YawOnline(DJIMotorInstance *m)
{
    return (uint8_t)(m->feed_cnt != 0u && DaemonIsOnline(m->daemon) &&
        m->measure.ecd < 8192u && isfinite(m->measure.speed_aps) &&
        (uint32_t)(HAL_GetTick() - m->last_feedback_ms) <= GIMBAL_SCAN_FEEDBACK_TIMEOUT_MS);
}

static uint8_t RemoteYawTrackingRequested(void)
{
    return !yaw_cmd.scan_auto_requested && yaw_cmd.stabilize_camera_yaw;
}

static float BigYawRunSpeedLimit(void)
{
    return RemoteYawTrackingRequested() ?
        GIMBAL_REMOTE_BIG_YAW_MAX_SPEED_DPS : GIMBAL_BIG_YAW_MAX_SPEED_DPS;
}

static CameraYawGroundFeedback remote_ground_feedback;

static void CheckBigYawContinuity(void)
{
    if (!YawOnline(big_yaw)) {
        big_sample_seen = 0u;
        return;
    }
    const uint32_t tick = big_yaw->last_feedback_ms;
    if (big_sample_seen && tick == big_last_sample_ms) return;
    if (big_sample_seen) {
        const float motion = fabsf((float)GimbalWrappedEncoderDelta(big_yaw->measure.ecd,
            big_last_ecd) * GIMBAL_ENCODER_DEG_PER_COUNT);
        const float allowed = 2.0f + BigYawRunSpeedLimit() *
            (float)(uint32_t)(tick - big_last_sample_ms) * 0.001f;
        if (motion > allowed) {
            if (!big_angle_fault && ++big_reference_epoch == 0u) big_reference_epoch = 1u;
            big_angle_fault = 1u;
        }
    }
    big_sample_seen = 1u;
    big_last_ecd = big_yaw->measure.ecd;
    big_last_sample_ms = tick;
    /* A true encoder reference jump cannot be recalibrated from stable ECD
     * alone. Keep invalid until a verified mechanical recalibration/reset;
     * ordinary CAN outages with an unchanged absolute reference auto-recover. */
}

static void ClearYawPID(DJIMotorInstance *motor)
{
    PIDInstance *p=&motor->motor_controller.speed_PID;
    p->Iout=p->ITerm=p->Last_ITerm=p->Output=p->Last_Output=p->Last_Err=p->Last_Dout=0.0f;
    p=&motor->motor_controller.angle_PID;
    p->Iout=p->ITerm=p->Last_ITerm=p->Output=p->Last_Output=p->Last_Err=p->Last_Dout=0.0f;
}

static void StopYaw(void)
{
    RemoteYawContinuityReset(&remote_yaw_continuity, 0u);
    DJIMotorStop(big_yaw);
    DJIMotorStop(small_yaw);
    BigYawSetSpinIntegral(&big_yaw->motor_controller.speed_PID, 0u);
    camera_yaw_hold = (CameraYawHold){0};
    remote_ground_feedback = (CameraYawGroundFeedback){0};
    big_spin_speed_ff = 0.0f;
    small_spin_speed_ff = 0.0f;
    DJIMotorOuterLoop(big_yaw, ANGLE_LOOP);
    scan_owned_yaw = 0u;
    ClearYawPID(big_yaw);
    ClearYawPID(small_yaw);
    big_yaw->motor_controller.angle_PID.Kp = GIMBAL_BIG_YAW_ANGLE_KP;
    small_yaw->motor_controller.angle_PID.Kp = GIMBAL_SMALL_YAW_ANGLE_KP;
}

static DJIMotorInstance *InitYaw(CAN_HandleTypeDef *bus, uint8_t id,
                                float angle_kp, float speed_kp, float speed_limit, float output_limit,
                                float *speed_feedforward)
{
    Motor_Init_Config_s c = {0};
    c.can_init_config.can_handle = bus;
    c.can_init_config.tx_id = id;
    c.motor_type = GM6020;
    c.controller_param_init_config.angle_PID.Kp = angle_kp;
    c.controller_param_init_config.angle_PID.DeadBand = 0.15f;
    c.controller_param_init_config.angle_PID.MaxOut = speed_limit;
    c.controller_param_init_config.speed_PID.Kp = speed_kp;
    c.controller_param_init_config.speed_PID.MaxOut = output_limit;
    c.controller_setting_init_config.angle_feedback_source = MOTOR_FEED;
    c.controller_setting_init_config.speed_feedback_source = MOTOR_FEED;
    c.controller_setting_init_config.outer_loop_type = ANGLE_LOOP;
    c.controller_setting_init_config.close_loop_type = ANGLE_LOOP | SPEED_LOOP;
    if (speed_feedforward)
    {
        c.controller_setting_init_config.feedforward_flag = SPEED_FEEDFORWARD;
        c.controller_param_init_config.speed_feedforward_ptr = speed_feedforward;
    }
    DJIMotorInstance *m = DJIMotorInit(&c);
    DJIMotorStop(m);
    return m;
}

void GimbalInit(void)
{
    yaw_imu = INS_Init();
    big_yaw = InitYaw(&hcan1, 3u, GIMBAL_BIG_YAW_ANGLE_KP, GIMBAL_BIG_YAW_SPEED_KP,
                      GIMBAL_BIG_YAW_HOME_MAX_SPEED_DPS, GIMBAL_BIG_YAW_CURRENT_LIMIT,
                      &big_spin_speed_ff);
    big_yaw->motor_controller.speed_PID.Improve = PID_Integral_Limit;
    big_yaw->motor_controller.speed_PID.IntegralLimit = GIMBAL_BIG_YAW_SPIN_INTEGRAL_LIMIT;
    small_yaw = InitYaw(&hcan2, 2u, GIMBAL_SMALL_YAW_ANGLE_KP, GIMBAL_SMALL_YAW_SPEED_KP,
                        GIMBAL_SMALL_YAW_MAX_SPEED_DPS, GIMBAL_SMALL_YAW_CURRENT_LIMIT, &small_spin_speed_ff);
    InitPitchAxis();
    soft_min = ((int32_t)SMALL_YAW_SOFT_CW_ECD - (int32_t)SMALL_YAW_ZERO_ECD) * GIMBAL_ENCODER_DEG_PER_COUNT;
    soft_max = ((int32_t)SMALL_YAW_SOFT_CCW_ECD - (int32_t)SMALL_YAW_ZERO_ECD) * GIMBAL_ENCODER_DEG_PER_COUNT;
    yaw_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    yaw_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    LOGINFO("[gimbal] remote-spin + local SEARCH/TRACK arbiter; bounded big-yaw speed PI");
}

static void BeginYaw(void)
{
    RemoteYawContinuityReset(&remote_yaw_continuity, 0u);
    remote_ground_feedback = (CameraYawGroundFeedback){0};
    big_yaw->motor_controller.angle_PID.Kp = GIMBAL_BIG_YAW_ANGLE_KP;
    small_yaw->motor_controller.angle_PID.Kp = GIMBAL_SMALL_YAW_ANGLE_KP;
    BigYawSetSpinIntegral(&big_yaw->motor_controller.speed_PID, 0u);
    small_zero_total = small_yaw->measure.total_angle - small_position;
    big_target = big_yaw->measure.total_angle;
    small_target = small_position;
    last_yaw_input = yaw_cmd.yaw;
    total_target = big_target + small_position;
    big_spin_speed_ff = 0.0f;
    small_spin_speed_ff = 0.0f;
    yaw_manual_moving = 0u;
    yaw_input_idle_s = yaw_brake_remaining_s = 0.0f;
    yaw_state = yaw_homed ? YAW_ACTIVE : YAW_HOME;
    big_yaw->motor_controller.angle_PID.MaxOut = yaw_homed ? BigYawRunSpeedLimit() :
                                                          GIMBAL_BIG_YAW_HOME_MAX_SPEED_DPS;
    small_yaw->motor_controller.angle_PID.MaxOut = yaw_homed ? GIMBAL_SMALL_YAW_MAX_SPEED_DPS :
                                                              GIMBAL_SMALL_YAW_HOME_MAX_SPEED_DPS;
    // Set targets before enabling either axis.
    DJIMotorSetRef(big_yaw, big_target);
    DJIMotorSetRef(small_yaw, small_zero_total + (yaw_homed ? small_target : 0.0f));
}

static void CoordinateYaw(float dt, float elapsed_s, uint8_t scan_input)
{
    const uint8_t remote_tracking = RemoteYawTrackingRequested();
    const float base_filter_s = remote_tracking ? CAMERA_REMOTE_YAW_FEEDFORWARD_FILTER_S :
                                                   CAMERA_YAW_FEEDFORWARD_FILTER_S;
    const float residual_filter_s = remote_tracking ? CAMERA_REMOTE_SMALL_YAW_RESIDUAL_FILTER_S :
                                                       CAMERA_SMALL_YAW_RESIDUAL_FILTER_S;
    big_yaw->motor_controller.angle_PID.Kp = remote_tracking ?
        GIMBAL_REMOTE_BIG_YAW_ANGLE_KP : GIMBAL_BIG_YAW_ANGLE_KP;
    small_yaw->motor_controller.angle_PID.Kp = remote_tracking ?
        GIMBAL_REMOTE_SMALL_YAW_ANGLE_KP : GIMBAL_SMALL_YAW_ANGLE_KP;
    const float big_speed_limit = BigYawRunSpeedLimit();
    const float big_position = big_yaw->measure.total_angle;
    const float actual_total = big_position + small_position;
    /* Both inputs are ground-heading increments, using the identical IMU hold,
     * motor PID, feedforward, residual compensation and joint protections. */
    const float input_step = scan_input ? scan_state.requested_yaw_rate_degps * elapsed_s :
        YawClamp(yaw_cmd.yaw - last_yaw_input,
                                     -GIMBAL_MANUAL_YAW_RATE_DPS * dt,
                                      GIMBAL_MANUAL_YAW_RATE_DPS * dt);
    last_yaw_input = yaw_cmd.yaw;
    float camera_heading = 0.0f;
    const uint8_t stabilize = (scan_input || yaw_cmd.stabilize_camera_yaw) &&
                              INS_ReadYaw(&camera_heading, CAMERA_YAW_IMU_TIMEOUT_MS);
    const float compensation = remote_tracking ?
        RemoteYawHoldStep(&camera_yaw_hold, &remote_yaw_continuity, stabilize, camera_heading,
                          actual_total, input_step, elapsed_s, big_speed_limit) :
        CameraYawHoldStepWithFilter(&camera_yaw_hold, stabilize, camera_heading,
                                   actual_total, input_step, elapsed_s, big_speed_limit, base_filter_s);
    if (remote_tracking && remote_yaw_continuity.diagnostic.fault_latched) {
        StopYaw();
        return;
    }
    BigYawSetSpinIntegral(&big_yaw->motor_controller.speed_PID, camera_yaw_hold.tracking);
    if (remote_tracking && remote_yaw_continuity.diagnostic.sample_rejected) {
        /* Freeze a single rejected derivative without deleting load torque. */
        PIDInstance *speed = &big_yaw->motor_controller.speed_PID;
        speed->Ki = 0;
        speed->ITerm = speed->Last_ITerm = 0;
    }
    if (camera_yaw_hold.tracking)
    {
        const float desired_rate = input_step / elapsed_s;
        const float ground_correction = CameraYawGroundFeedbackStep(&remote_ground_feedback,
            remote_tracking, camera_heading, camera_yaw_hold.heading_error_deg, desired_rate, elapsed_s);
        const float corrected_world_rate = desired_rate + ground_correction;
        total_target = camera_yaw_hold.relative_target_deg;
        big_target += compensation;
        big_spin_speed_ff = CameraYawBigFeedforwardWithTuning(camera_yaw_hold.speed_feedforward_dps,
            corrected_world_rate, small_position, big_speed_limit,
            remote_tracking ? CAMERA_REMOTE_BIG_YAW_RECENTER_KP : CAMERA_BIG_YAW_RECENTER_KP,
            remote_tracking ? CAMERA_REMOTE_BIG_YAW_RECENTER_MAX_DPS : CAMERA_BIG_YAW_RECENTER_MAX_DPS);
        const float residual = CameraYawSmallResidualWithLimit(corrected_world_rate,
            camera_yaw_hold.speed_feedforward_dps, big_yaw->measure.speed_aps,
            remote_tracking ? CAMERA_REMOTE_SMALL_YAW_RESIDUAL_MAX_DPS : CAMERA_SMALL_YAW_RESIDUAL_MAX_DPS);
        const float blend = dt / (residual_filter_s + dt);
        small_spin_speed_ff += blend * (residual - small_spin_speed_ff);
        // Apply the soft-boundary taper AFTER filtering so an old outward
        // command cannot remain at the boundary. Inward motion stays available.
        small_spin_speed_ff = CameraYawLimitSmallRate(small_spin_speed_ff, small_position, soft_min, soft_max);
    }
    else
    {
        remote_ground_feedback = (CameraYawGroundFeedback){0};
        big_spin_speed_ff = 0.0f;
        small_spin_speed_ff = 0.0f;
    }
    small_yaw->motor_controller.angle_PID.MaxOut =
        GIMBAL_SMALL_YAW_MAX_SPEED_DPS - fabsf(small_spin_speed_ff);
    big_yaw->motor_controller.angle_PID.MaxOut =
        big_speed_limit - fabsf(big_spin_speed_ff);
    yaw_brake_remaining_s = fmaxf(0.0f, yaw_brake_remaining_s - dt);
    if (fabsf(input_step) > 0.0001f)
    {
        yaw_manual_moving = 1u;
        yaw_input_idle_s = yaw_brake_remaining_s = 0.0f;
        if (!camera_yaw_hold.tracking)
            total_target = YawClamp(total_target, actual_total - GIMBAL_YAW_TARGET_LEAD_DEG,
                                                 actual_total + GIMBAL_YAW_TARGET_LEAD_DEG);
    }
    else if (yaw_manual_moving)
    {
        yaw_input_idle_s += dt;
        if (yaw_input_idle_s >= GIMBAL_YAW_RELEASE_DELAY_S)
        {
            // Cancel both queued pointing error and the big-axis catch-up.
            // Position loops now request braking at the actual release pose.
            total_target = actual_total;
            big_target = big_position;
            if (camera_yaw_hold.tracking)
            {
                camera_yaw_hold.heading_target_deg = camera_heading;
                camera_yaw_hold.heading_error_deg = 0.0f;
            }
            yaw_manual_moving = 0u;
            yaw_brake_remaining_s = GIMBAL_YAW_BRAKE_TIME_S;
            LOGINFO("[dual-yaw] stick released; hold_total_cdeg=%d big_speed_cdps=%d small_speed_cdps=%d",
                    (int)(total_target * 100.0f), (int)(big_yaw->measure.speed_aps * 100.0f),
                    (int)(small_yaw->measure.speed_aps * 100.0f));
        }
    }
    // Do not accumulate unreachable pointing commands beyond the small joint's
    // available travel while the big axis is still catching up.
    const float joint_input_step = camera_yaw_hold.tracking ? 0.0f : input_step;
    total_target = YawClamp(total_target + joint_input_step,
                            big_yaw->measure.total_angle + soft_min,
                            big_yaw->measure.total_angle + soft_max);
    const float desired_big = total_target; // Small yaw should return to zero.
    const float small_abs = fabsf(small_position);
    const float boundary = small_position >= 0.0f ? soft_max : -soft_min;
    // Increase takeover smoothly as the measured small joint approaches a limit.
    const float takeover = YawClamp(small_abs / boundary, 0.0f, 1.0f);
    const float rate = camera_yaw_hold.tracking ? big_speed_limit :
        yaw_manual_moving ? GIMBAL_BIG_YAW_FOLLOW_RATE_DPS + takeover *
        fmaxf(0.0f, GIMBAL_MANUAL_YAW_RATE_DPS - GIMBAL_BIG_YAW_FOLLOW_RATE_DPS) :
        (yaw_brake_remaining_s > 0.0f ? 0.0f : GIMBAL_YAW_RECENTER_RATE_DPS);
    const float big_step = fminf(rate, big_speed_limit) * dt;
    big_target += YawClamp(desired_big - big_target, -big_step, big_step);
    big_target = YawClamp(big_target, big_position - GIMBAL_BIG_YAW_TARGET_LEAD_DEG,
                                     big_position + GIMBAL_BIG_YAW_TARGET_LEAD_DEG);
    // Compensate actual big-axis movement, not just its command trajectory.
    small_target = YawClamp(total_target - big_yaw->measure.total_angle, soft_min, soft_max);
    DJIMotorSetRef(big_yaw, big_target);
    DJIMotorSetRef(small_yaw, small_zero_total + small_target);
}

void GimbalSubmitAimTarget(float yaw_world_deg, float pitch_joint_deg, uint8_t valid)
{
    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
    aim_target = (GimbalAimTarget){ .yaw_world_deg = yaw_world_deg,
        .pitch_joint_deg = pitch_joint_deg, .sample_time_ms = HAL_GetTick(),
        .seen = 1u, .valid = valid && isfinite(yaw_world_deg) && isfinite(pitch_joint_deg) };
    __set_PRIMASK(irq);
}

void GimbalGetScanState(GimbalScanState *state)
{
    /* State is owned by the robot task, the same task serializing USB feedback. */
    *state = scan_state;
}

static void UpdateScanState(uint32_t now, float elapsed_s, uint8_t enabled, int32_t small_delta)
{
    GimbalScanInput in = {0};
    in.enabled = enabled;
    in.auto_requested = yaw_cmd.scan_auto_requested;
    in.manual_override = yaw_cmd.scan_manual_override;
    in.manual_rate_dps = yaw_cmd.scan_manual_rate_dps;
    in.link_blocked = yaw_cmd.scan_link_blocked;
    in.stop_requested = yaw_cmd.scan_stop_requested;
    in.ready = yaw_state == YAW_ACTIVE && pitch_state == PITCH_ACTIVE && !yaw_cmd.navigation_hold_zero;
    in.angle_valid = YawOnline(big_yaw) && !big_angle_fault;
    if (big_angle_fault) in.faults |= GIMBAL_SCAN_FAULT_YAW_FEEDBACK;
    if (!YawOnline(big_yaw) || !YawOnline(small_yaw)) in.faults |= GIMBAL_SCAN_FAULT_YAW_FEEDBACK;
    if (!PitchFeedbackValid()) in.faults |= GIMBAL_SCAN_FAULT_PITCH_FEEDBACK;
    if (yaw_state == YAW_FAULT || pitch_state == PITCH_HARD_RANGE_FAULT ||
        pitch_state == PITCH_HOME_TIMEOUT_FAULT || !PitchWithinHardRange() ||
        small_delta < -SMALL_YAW_HARD_CW_DELTA_COUNTS - SMALL_YAW_HARD_LIMIT_TOLERANCE_COUNTS ||
        small_delta > SMALL_YAW_HARD_CCW_DELTA_COUNTS + SMALL_YAW_HARD_LIMIT_TOLERANCE_COUNTS)
        in.faults |= GIMBAL_SCAN_FAULT_AXIS_RANGE;
    if (yaw_cmd.scan_paused) in.faults |= GIMBAL_SCAN_FAULT_PAUSE;
    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
    in.aim = aim_target;
    __set_PRIMASK(irq);
    control_aim = in.aim;
    float heading = 0.0f;
    const uint8_t imu_ok = INS_ReadYaw(&heading, CAMERA_YAW_IMU_TIMEOUT_MS) && isfinite(heading);
    in.aim_heading_deg = heading;
    if ((in.auto_requested || scan_owned_yaw) && !imu_ok)
        in.faults |= GIMBAL_SCAN_FAULT_IMU;
    const float joint_heading=big_yaw->measure.total_angle+small_position;
    if (imu_ok && in.angle_valid && elapsed_s>0.0f && elapsed_s<=0.02f) {
        if (scan_imu_sample_valid && (in.auto_requested || scan_owned_yaw)) {
            const float chassis_delta=heading-scan_last_imu_heading-
                                      (joint_heading-scan_last_joint_heading);
            if (fabsf(chassis_delta/elapsed_s)>CAMERA_YAW_MAX_SAMPLE_RATE_DPS)
                in.faults|=GIMBAL_SCAN_FAULT_IMU;
        }
        scan_last_imu_heading=heading;
        scan_last_joint_heading=joint_heading;
        scan_imu_sample_valid=1u;
    } else scan_imu_sample_valid=0u;
    /* Ramp a new scan from zero ground-rate demand; never seed it with the
     * relative motor speed, which can contain counter-rotation of the base. */
    if (!scan_owned_yaw && in.auto_requested && in.ready)
        scan_state.requested_yaw_rate_degps = 0.0f;
    GimbalScanStep(&scan_state, &in, now, elapsed_s);
}

static void RunScanYaw(float dt, float elapsed_s)
{
    scan_owned_yaw = 1u;
    CoordinateYaw(dt, elapsed_s, 1u);
    if (!camera_yaw_hold.tracking)
    {
        /* A bad/jumping IMU sample must not silently fall back to joint hold
         * while an autonomous ground-rate scan is being requested. */
        scan_state.scan_mode = GIMBAL_SCAN_FAULT;
        scan_state.fault_mask |= GIMBAL_SCAN_FAULT_IMU | GIMBAL_SCAN_FAULT_REARM;
        scan_state.fault_latched = 1u;
        scan_state.recovery_timing = 0u;
        scan_state.state_bits &= (uint16_t)~1u;
        scan_state.requested_yaw_rate_degps = 0.0f;
    }
}

void GimbalTask(void)
{
    const uint32_t now = HAL_GetTick();
    const float elapsed_s = yaw_tick ? (uint32_t)(now - yaw_tick) * 0.001f : 0.005f;
    const float dt = YawClamp(elapsed_s, 0.001f, 0.02f);
    yaw_tick = now;
    SubGetMessage(yaw_sub, &yaw_cmd);
    if (!RemoteYawTrackingRequested() ||
        (yaw_cmd.gimbal_mode != GIMBAL_GYRO_MODE && yaw_cmd.gimbal_mode != GIMBAL_AIM_MODE))
        RemoteYawContinuityReset(&remote_yaw_continuity, 1u);
    const int32_t delta = SmallDelta();
    small_position = delta * GIMBAL_ENCODER_DEG_PER_COUNT;
    const uint8_t online = YawOnline(big_yaw) && YawOnline(small_yaw);
    const uint8_t active = yaw_cmd.gimbal_mode == GIMBAL_GYRO_MODE || yaw_cmd.gimbal_mode == GIMBAL_AIM_MODE;
    CheckBigYawContinuity();
    UpdateScanState(now, elapsed_s, active, delta);
    if (!online || !active)
    {
        StopYaw();
        if (yaw_state != YAW_FAULT) yaw_state = YAW_WAIT;
    }
    else if (yaw_state == YAW_FAULT)
        StopYaw();
    else if (RemoteYawTrackingRequested() && remote_yaw_continuity.diagnostic.fault_latched)
        StopYaw();
    else if (delta < -SMALL_YAW_HARD_CW_DELTA_COUNTS - SMALL_YAW_HARD_LIMIT_TOLERANCE_COUNTS ||
             delta > SMALL_YAW_HARD_CCW_DELTA_COUNTS + SMALL_YAW_HARD_LIMIT_TOLERANCE_COUNTS)
    {
        StopYaw();
        yaw_state = YAW_FAULT;
        LOGERROR("[dual-yaw] small joint outside hard range; both axes stopped");
    }
    else
    {
        if (yaw_state == YAW_WAIT) BeginYaw();
        if (yaw_state == YAW_HOME)
        {
            small_target = 0.0f;
            DJIMotorSetRef(big_yaw, big_target);
            DJIMotorSetRef(small_yaw, small_zero_total);
            if (fabsf(small_position) <= SMALL_YAW_HOME_TOLERANCE_DEG)
            {
                yaw_homed = 1u;
                yaw_state = YAW_ACTIVE;
                small_yaw->motor_controller.angle_PID.MaxOut = GIMBAL_SMALL_YAW_MAX_SPEED_DPS;
                total_target = big_yaw->measure.total_angle + small_position;
                last_yaw_input = yaw_cmd.yaw;
                LOGINFO("[dual-yaw] small yaw homed; coordinated control enabled");
            }
        }
        else if (yaw_cmd.navigation_hold_zero)
        {
            /* Reuse the formal angle/speed loops, but command the calibrated
             * nearest-turn mechanical zeros instead of a manual/IMU heading. */
            BigYawSetSpinIntegral(&big_yaw->motor_controller.speed_PID, 0u);
            camera_yaw_hold = (CameraYawHold){0};
            big_spin_speed_ff = 0.0f;
            small_spin_speed_ff = 0.0f;
            big_yaw->motor_controller.angle_PID.MaxOut = GIMBAL_BIG_YAW_HOME_MAX_SPEED_DPS;
            small_yaw->motor_controller.angle_PID.MaxOut = GIMBAL_SMALL_YAW_HOME_MAX_SPEED_DPS;
            big_target = BigZeroTarget();
            small_target = 0.0f;
            total_target = big_target;
            last_yaw_input = yaw_cmd.yaw;
            DJIMotorSetRef(big_yaw, big_target);
            DJIMotorSetRef(small_yaw, small_zero_total);
        }
        else if (yaw_cmd.scan_auto_requested ||
                 (scan_owned_yaw && fabsf(scan_state.requested_yaw_rate_degps) > 0.0001f))
        {
            if (scan_state.scan_mode != GIMBAL_SCAN_FAULT) {
                if (!scan_owned_yaw) BeginYaw(); /* Rebase, never resume a stale angle target. */
                RunScanYaw(dt, elapsed_s);
            }
        }
        else
        {
            if (scan_owned_yaw)
            {
                last_yaw_input = yaw_cmd.yaw;
                scan_owned_yaw = 0u;
            }
            CoordinateYaw(dt, elapsed_s, 0u);
        }
        if ((RemoteYawTrackingRequested() && remote_yaw_continuity.diagnostic.fault_latched) ||
            ((yaw_cmd.scan_auto_requested || scan_owned_yaw) && scan_state.scan_mode == GIMBAL_SCAN_FAULT))
            StopYaw();
        else
        {
            DJIMotorEnable(big_yaw);
            DJIMotorEnable(small_yaw);
        }
    }
    PitchTask(dt, &yaw_cmd);
    if (now - yaw_log_tick >= 1000u)
    {
        yaw_log_tick = now;
        LOGINFO("[dual-yaw] state=%d mode=%d fb=%d/%d ecd=%u/%u small_cdeg=%d target_cdeg=%d big_deg=%d total_deg=%d input_cdeg=%d out=%d/%d err_cdeg=%d speed_cdps=%d/%d moving=%d",
                (int)yaw_state, (int)yaw_cmd.gimbal_mode, YawOnline(big_yaw), YawOnline(small_yaw),
                (unsigned)big_yaw->measure.ecd, (unsigned)small_yaw->measure.ecd,
                (int)(small_position * 100.0f), (int)(small_target * 100.0f),
                (int)big_yaw->measure.total_angle, (int)total_target, (int)(yaw_cmd.yaw * 100.0f),
                (int)big_yaw->motor_controller.speed_PID.Output, (int)small_yaw->motor_controller.speed_PID.Output,
                (int)((total_target - big_yaw->measure.total_angle - small_position) * 100.0f),
                (int)(big_yaw->measure.speed_aps * 100.0f), (int)(small_yaw->measure.speed_aps * 100.0f),
                (int)yaw_manual_moving);
        if (yaw_cmd.stabilize_camera_yaw || scan_owned_yaw)
            LOGINFO("[camera-yaw] tracking=%d ff_cdps=%d heading_cdeg=%d target_cdeg=%d error_cdeg=%d small_ff_cdps=%d big_ff_cdps=%d",
                    (int)camera_yaw_hold.tracking, (int)(camera_yaw_hold.speed_feedforward_dps * 100.0f),
                    (int)(yaw_imu->YawTotalAngle * 100.0f),
                    (int)(camera_yaw_hold.heading_target_deg * 100.0f),
                    (int)(camera_yaw_hold.heading_error_deg * 100.0f), (int)(small_spin_speed_ff * 100.0f),
                    (int)(big_spin_speed_ff * 100.0f));
        if (yaw_cmd.stabilize_camera_yaw || scan_owned_yaw)
            LOGINFO("[big-yaw-speed] ref_cdps=%d actual_cdps=%d error_cdps=%d out=%d iout=%d ki=%d feedback_current=%d temp=%u",
                    (int)(big_yaw->motor_controller.speed_PID.Ref * 100.0f),
                    (int)(big_yaw->measure.speed_aps * 100.0f),
                    (int)(big_yaw->motor_controller.speed_PID.Err * 100.0f),
                    (int)big_yaw->motor_controller.speed_PID.Output,
                    (int)big_yaw->motor_controller.speed_PID.Iout,
                    (int)big_yaw->motor_controller.speed_PID.Ki,
                    (int)big_yaw->measure.real_current, (unsigned)big_yaw->measure.temperature);
    }
    yaw_feedback.gimbal_imu_data = *yaw_imu;
    yaw_feedback.yaw_motor_single_round_angle = (uint16_t)big_yaw->measure.angle_single_round;
    yaw_feedback.pitch_motor_single_round_angle = (uint16_t)pitch_motor->measure.angle_single_round;
    yaw_feedback.big_yaw_ecd = big_yaw->measure.ecd;
    yaw_feedback.small_yaw_ecd = small_yaw->measure.ecd;
    yaw_feedback.muzzle_yaw_relative_deg = ChassisMuzzleHeadingDeg(yaw_feedback.big_yaw_ecd,
        yaw_feedback.small_yaw_ecd, YAW_CHASSIS_ALIGN_ECD, SMALL_YAW_ZERO_ECD);
    yaw_feedback.yaw_feedback_tick_ms = now;
    yaw_feedback.muzzle_heading_valid = online && yaw_state != YAW_FAULT &&
        yaw_feedback.big_yaw_ecd < 8192u && yaw_feedback.small_yaw_ecd < 8192u;
    yaw_feedback.camera_yaw_load = CameraYawSpinLoad(&camera_yaw_hold, small_position, soft_min, soft_max);
    PubPushMessage(yaw_pub, &yaw_feedback);
}

uint8_t GimbalNavigationHoldHealthy(void)
{
    const uint32_t now = HAL_GetTick();
    const uint8_t commanded = yaw_cmd.navigation_hold_zero &&
                              yaw_cmd.gimbal_mode == GIMBAL_GYRO_MODE;
    const uint8_t big_online = YawOnline(big_yaw);
    const uint8_t small_online = YawOnline(small_yaw);
    const uint8_t pitch_online = PitchFeedbackValid();
    const float big_signed_error = (float)GimbalWrappedEncoderDelta(
        big_yaw->measure.ecd, YAW_CHASSIS_ALIGN_ECD) * GIMBAL_ENCODER_DEG_PER_COUNT;
    const float small_signed_error = (float)GimbalWrappedEncoderDelta(
        small_yaw->measure.ecd, SMALL_YAW_ZERO_ECD) * GIMBAL_ENCODER_DEG_PER_COUNT;
    const float pitch_signed_error = (float)GimbalWrappedEncoderDelta(
        pitch_motor->measure.ecd, PITCH_HORIZON_ECD) * GIMBAL_ENCODER_DEG_PER_COUNT;
    const float big_error = fabsf(big_signed_error);
    const float small_error = fabsf(small_signed_error);
    const float pitch_error = fabsf(pitch_signed_error);

    nav_diag.sample_tick_ms = now;
    nav_diag.big_yaw_sample_time_ms = big_yaw->feed_cnt ?
        big_yaw->last_feedback_ms : 0u;
    nav_diag.big_yaw_ecd = big_yaw->measure.ecd;
    nav_diag.small_yaw_ecd = small_yaw->measure.ecd;
    nav_diag.pitch_ecd = pitch_motor->measure.ecd;
    nav_diag.big_yaw_rate_degps = big_yaw->measure.speed_aps;
    nav_diag.big_yaw_feedback_age_ms = big_yaw->feed_cnt ?
        (uint32_t)(now - big_yaw->last_feedback_ms) : 0xFFFFFFFFu;
    nav_diag.small_yaw_feedback_age_ms = small_yaw->feed_cnt ?
        (uint32_t)(now - small_yaw->last_feedback_ms) : 0xFFFFFFFFu;
    nav_diag.pitch_feedback_age_ms = pitch_motor->feed_cnt ?
        (uint32_t)(now - pitch_motor->last_feedback_ms) : 0xFFFFFFFFu;
    nav_diag.big_yaw_error_cdeg = (int32_t)(big_signed_error * 100.0f);
    nav_diag.small_yaw_error_cdeg = (int32_t)(small_signed_error * 100.0f);
    nav_diag.pitch_error_cdeg = (int32_t)(pitch_signed_error * 100.0f);
    nav_diag.navigation_hold_commanded = commanded;
    nav_diag.big_yaw_online = big_online;
    nav_diag.small_yaw_online = small_online;
    nav_diag.pitch_online = pitch_online;
    nav_diag.yaw_state = (uint8_t)yaw_state;
    nav_diag.pitch_state = (uint8_t)pitch_state;
    nav_diag.big_yaw_angle_valid = big_online && !big_angle_fault;
    nav_diag.reference_epoch = big_reference_epoch;
    float diagnostic_heading=0.0f;
    nav_diag.imu_valid=INS_ReadYaw(&diagnostic_heading,CAMERA_YAW_IMU_TIMEOUT_MS) &&
                       isfinite(diagnostic_heading) && !(scan_state.fault_mask&GIMBAL_SCAN_FAULT_IMU);
    nav_diag.scan_recovering=scan_state.fault_latched;

    if (!commanded)
    {
        nav_hold_acquired = 0u;
        nav_big_hold_fault_latched = 0u;
        nav_big_violation_start_ms = 0u;
        nav_diag.big_yaw_violation_ms = 0u;
        nav_diag.hold_acquired = 0u;
        nav_diag.hold_fault_latched = 0u;
        nav_diag.hold_healthy = 0u;
        return 0u;
    }

    if (!big_online || !small_online || !pitch_online ||
        yaw_state != YAW_ACTIVE || pitch_state != PITCH_ACTIVE)
    {
        nav_diag.hold_acquired = nav_hold_acquired;
        nav_diag.hold_fault_latched = nav_big_hold_fault_latched;
        nav_diag.hold_healthy = 0u;
        return 0u;
    }

    if (!nav_hold_acquired)
    {
        if (big_error <= GIMBAL_NAV_ENTRY_TOLERANCE_DEG &&
            small_error <= GIMBAL_NAV_ENTRY_TOLERANCE_DEG &&
            pitch_error <= GIMBAL_NAV_ENTRY_TOLERANCE_DEG)
        {
            nav_hold_acquired = 1u;
            nav_big_hold_fault_latched = 0u;
            nav_big_violation_start_ms = 0u;
        }
        nav_diag.hold_acquired = nav_hold_acquired;
        nav_diag.hold_fault_latched = nav_big_hold_fault_latched;
        nav_diag.hold_healthy = nav_hold_acquired;
        return nav_hold_acquired;
    }

    if (big_error > GIMBAL_NAV_BIG_YAW_RUN_TOLERANCE_DEG)
    {
        if (nav_big_violation_start_ms == 0u)
        {
            nav_big_violation_start_ms = now;
            nav_diag.big_yaw_violation_ms = 0u;
        }
        else
            nav_diag.big_yaw_violation_ms = (uint32_t)(now - nav_big_violation_start_ms);
        if (nav_diag.big_yaw_violation_ms >= GIMBAL_NAV_BIG_YAW_FAULT_TIME_MS)
            nav_big_hold_fault_latched = 1u;
    }
    else
    {
        nav_big_violation_start_ms = 0u;
        nav_diag.big_yaw_violation_ms = 0u;
    }

    nav_diag.hold_acquired = nav_hold_acquired;
    nav_diag.hold_fault_latched = nav_big_hold_fault_latched;
    nav_diag.hold_healthy = !nav_big_hold_fault_latched &&
        small_error <= GIMBAL_NAV_ENTRY_TOLERANCE_DEG &&
        pitch_error <= GIMBAL_NAV_ENTRY_TOLERANCE_DEG;
    return nav_diag.hold_healthy;
}

const volatile GimbalNavigationDiagnostics *GimbalNavigationGetDiagnostics(void)
{
    return &nav_diag;
}
