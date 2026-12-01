#if 0 // Pitch-only test retained for later debugging; no pitch motor registration.
#include "gimbal.h"
#include "bsp_log.h"
#include "daemon.h"
#include "dji_motor.h"
#include "gimbal_tuning.h"
#include "ins_task.h"
#include "message_center.h"
#include "robot_def.h"

typedef enum { PITCH_WAIT_FEEDBACK = 0, PITCH_HOMING, PITCH_ACTIVE, PITCH_HARD_RANGE_FAULT } PitchState;
static attitude_t *gimbal_imu_data;
static DJIMotorInstance *pitch_motor;
static Publisher_t *gimbal_pub;
static Subscriber_t *gimbal_sub;
static Gimbal_Upload_Data_s gimbal_feedback_data;
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;
static PitchState pitch_state;
static uint8_t pitch_homed;
static float pitch_target_deg; // Joint angle: muzzle up is positive.
static float pitch_position_deg;
static float pitch_horizon_total_deg;
static float last_pitch_command_deg;
static uint32_t last_task_tick;
static uint32_t last_status_tick;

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
    return (uint8_t)(pitch_motor->feed_cnt != 0u && DaemonIsOnline(pitch_motor->daemon));
}

static uint8_t PitchWithinHardRange(void)
{
    const int32_t ecd = pitch_motor->measure.ecd;
    return (uint8_t)(ecd >= (int32_t)PITCH_UP_HARD_ECD - PITCH_HARD_LIMIT_TOLERANCE_COUNTS &&
                     ecd <= (int32_t)PITCH_DOWN_HARD_ECD + PITCH_HARD_LIMIT_TOLERANCE_COUNTS);
}

static void PublishFeedback(void)
{
    gimbal_feedback_data.gimbal_imu_data = *gimbal_imu_data;
    // Both yaw axes are disabled in this single-axis test.
    gimbal_feedback_data.yaw_motor_single_round_angle = 0u;
    gimbal_feedback_data.pitch_motor_single_round_angle =
        (uint16_t)pitch_motor->measure.angle_single_round;
    PubPushMessage(gimbal_pub, &gimbal_feedback_data);
}

void GimbalInit(void)
{
    Motor_Init_Config_s config = {0};
    gimbal_imu_data = INS_Init();
    config.can_init_config.can_handle = &hcan2;
    config.can_init_config.tx_id = 6u;
    config.motor_type = GM6020;
    config.controller_param_init_config.angle_PID.Kp = GIMBAL_PITCH_ANGLE_KP;
    config.controller_param_init_config.angle_PID.DeadBand = 0.15f;
    config.controller_param_init_config.angle_PID.MaxOut = GIMBAL_PITCH_MAX_SPEED_DPS;
    config.controller_param_init_config.speed_PID.Kp = GIMBAL_PITCH_SPEED_KP;
    config.controller_param_init_config.speed_PID.MaxOut = GIMBAL_PITCH_CURRENT_LIMIT;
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
    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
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

static void RunPitchControl(float dt)
{
    const float delta = gimbal_cmd_recv.pitch - last_pitch_command_deg;
    const float step = ClampFloat(delta, -GIMBAL_MANUAL_PITCH_RATE_DPS * dt,
                                  GIMBAL_MANUAL_PITCH_RATE_DPS * dt);
    const float lower = (float)WrappedEncoderDelta(PITCH_HORIZON_ECD, PITCH_DOWN_SOFT_ECD) *
                        GIMBAL_ENCODER_DEG_PER_COUNT;
    const float upper = (float)WrappedEncoderDelta(PITCH_HORIZON_ECD, PITCH_UP_SOFT_ECD) *
                        GIMBAL_ENCODER_DEG_PER_COUNT;
    last_pitch_command_deg = gimbal_cmd_recv.pitch;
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

void GimbalTask(void)
{
    const uint32_t now = HAL_GetTick();
    float dt = last_task_tick ? (float)(now - last_task_tick) * 0.001f : 0.005f;
    last_task_tick = now;
    dt = ClampFloat(dt, 0.001f, 0.02f);
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);
    pitch_position_deg = (float)WrappedEncoderDelta(PITCH_HORIZON_ECD, pitch_motor->measure.ecd) *
                         GIMBAL_ENCODER_DEG_PER_COUNT;
    if ((uint32_t)(now - last_status_tick) >= 1000u)
    {
        last_status_tick = now;
        LOGINFO("[pitch-test] mode=%d state=%d fb=%d enable=%d ecd=%u pos_cdeg=%d target_cdeg=%d speed_cdps=%d input_cdeg=%d output=%d",
                (int)gimbal_cmd_recv.gimbal_mode, (int)pitch_state,
                PitchFeedbackValid(), (int)pitch_motor->stop_flag,
                (unsigned)pitch_motor->measure.ecd, (int)(pitch_position_deg * 100.0f),
                (int)(pitch_target_deg * 100.0f), (int)(pitch_motor->measure.speed_aps * 100.0f),
                (int)(gimbal_cmd_recv.pitch * 100.0f),
                (int)pitch_motor->motor_controller.speed_PID.Output);
    }
    if (!PitchFeedbackValid() || (gimbal_cmd_recv.gimbal_mode != GIMBAL_GYRO_MODE &&
                                  gimbal_cmd_recv.gimbal_mode != GIMBAL_AIM_MODE))
    {
        DJIMotorStop(pitch_motor);
        if (pitch_state != PITCH_HARD_RANGE_FAULT)
            pitch_state = PITCH_WAIT_FEEDBACK;
    }
    else if (pitch_state == PITCH_HARD_RANGE_FAULT)
        DJIMotorStop(pitch_motor);
    else if (!PitchWithinHardRange())
    {
        DJIMotorStop(pitch_motor);
        pitch_state = PITCH_HARD_RANGE_FAULT;
        LOGERROR("[pitch-test] encoder outside calibrated hard range; output disabled");
    }
    else if (pitch_state == PITCH_WAIT_FEEDBACK)
        BeginPitchControl();
    else if (pitch_state == PITCH_HOMING)
        RunPitchHoming();
    else
        RunPitchControl(dt);
    PublishFeedback();
}
#endif

#include "gimbal.h"
#include "bsp_log.h"
#include "daemon.h"
#include "dji_motor.h"
#include "gimbal_tuning.h"
#include "ins_task.h"
#include "message_center.h"
#include "robot_def.h"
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

static uint8_t YawOnline(DJIMotorInstance *m)
{
    return (uint8_t)(m->feed_cnt != 0u && DaemonIsOnline(m->daemon));
}

static void StopYaw(void)
{
    DJIMotorStop(big_yaw);
    DJIMotorStop(small_yaw);
}

static DJIMotorInstance *InitYaw(CAN_HandleTypeDef *bus, uint8_t id,
                                float angle_kp, float speed_kp, float speed_limit, float output_limit)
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
    DJIMotorInstance *m = DJIMotorInit(&c);
    DJIMotorStop(m);
    return m;
}

void GimbalInit(void)
{
    yaw_imu = INS_Init();
    big_yaw = InitYaw(&hcan1, 3u, GIMBAL_BIG_YAW_ANGLE_KP, GIMBAL_BIG_YAW_SPEED_KP,
                      GIMBAL_BIG_YAW_MAX_SPEED_DPS, GIMBAL_BIG_YAW_CURRENT_LIMIT);
    small_yaw = InitYaw(&hcan2, 2u, GIMBAL_SMALL_YAW_ANGLE_KP, GIMBAL_SMALL_YAW_SPEED_KP,
                        GIMBAL_SMALL_YAW_MAX_SPEED_DPS, GIMBAL_SMALL_YAW_CURRENT_LIMIT);
    soft_min = ((int32_t)SMALL_YAW_SOFT_CW_ECD - (int32_t)SMALL_YAW_ZERO_ECD) * GIMBAL_ENCODER_DEG_PER_COUNT;
    soft_max = ((int32_t)SMALL_YAW_SOFT_CCW_ECD - (int32_t)SMALL_YAW_ZERO_ECD) * GIMBAL_ENCODER_DEG_PER_COUNT;
    yaw_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    yaw_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}

static void BeginYaw(void)
{
    small_zero_total = small_yaw->measure.total_angle - small_position;
    big_target = big_yaw->measure.total_angle;
    small_target = small_position;
    last_yaw_input = yaw_cmd.yaw;
    total_target = big_target + small_position;
    yaw_state = yaw_homed ? YAW_ACTIVE : YAW_HOME;
    small_yaw->motor_controller.angle_PID.MaxOut = yaw_homed ? GIMBAL_SMALL_YAW_MAX_SPEED_DPS :
                                                              GIMBAL_SMALL_YAW_HOME_MAX_SPEED_DPS;
    // Set targets before enabling either axis.
    DJIMotorSetRef(big_yaw, big_target);
    DJIMotorSetRef(small_yaw, small_zero_total + (yaw_homed ? small_target : 0.0f));
}

static void CoordinateYaw(float dt)
{
    const float input_step = YawClamp(yaw_cmd.yaw - last_yaw_input,
                                     -GIMBAL_MANUAL_YAW_RATE_DPS * dt,
                                      GIMBAL_MANUAL_YAW_RATE_DPS * dt);
    last_yaw_input = yaw_cmd.yaw;
    // Do not accumulate unreachable pointing commands beyond the small joint's
    // available travel while the big axis is still catching up.
    total_target = YawClamp(total_target + input_step,
                            big_yaw->measure.total_angle + soft_min,
                            big_yaw->measure.total_angle + soft_max);
    const float desired_big = total_target; // Small yaw should return to zero.
    const float small_abs = fabsf(small_position);
    const float boundary = small_position >= 0.0f ? soft_max : -soft_min;
    // Increase takeover smoothly as the measured small joint approaches a limit.
    const float takeover = YawClamp(small_abs / boundary, 0.0f, 1.0f);
    const float rate = GIMBAL_BIG_YAW_FOLLOW_RATE_DPS + takeover *
        fmaxf(0.0f, GIMBAL_MANUAL_YAW_RATE_DPS - GIMBAL_BIG_YAW_FOLLOW_RATE_DPS);
    const float big_step = fminf(rate, GIMBAL_BIG_YAW_MAX_SPEED_DPS) * dt;
    big_target += YawClamp(desired_big - big_target, -big_step, big_step);
    // Compensate actual big-axis movement, not just its command trajectory.
    small_target = YawClamp(total_target - big_yaw->measure.total_angle, soft_min, soft_max);
    DJIMotorSetRef(big_yaw, big_target);
    DJIMotorSetRef(small_yaw, small_zero_total + small_target);
}

void GimbalTask(void)
{
    const uint32_t now = HAL_GetTick();
    const float dt = YawClamp(yaw_tick ? (now - yaw_tick) * 0.001f : 0.005f, 0.001f, 0.02f);
    yaw_tick = now;
    SubGetMessage(yaw_sub, &yaw_cmd);
    const int32_t delta = SmallDelta();
    small_position = delta * GIMBAL_ENCODER_DEG_PER_COUNT;
    const uint8_t online = YawOnline(big_yaw) && YawOnline(small_yaw);
    const uint8_t active = yaw_cmd.gimbal_mode == GIMBAL_GYRO_MODE || yaw_cmd.gimbal_mode == GIMBAL_AIM_MODE;
    if (!online || !active)
    {
        StopYaw();
        if (yaw_state != YAW_FAULT) yaw_state = YAW_WAIT;
    }
    else if (yaw_state == YAW_FAULT)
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
        else CoordinateYaw(dt);
        DJIMotorEnable(big_yaw);
        DJIMotorEnable(small_yaw);
    }
    if (now - yaw_log_tick >= 1000u)
    {
        yaw_log_tick = now;
        LOGINFO("[dual-yaw] state=%d mode=%d fb=%d/%d ecd=%u/%u small_cdeg=%d target_cdeg=%d big_deg=%d total_deg=%d input_cdeg=%d out=%d/%d",
                (int)yaw_state, (int)yaw_cmd.gimbal_mode, YawOnline(big_yaw), YawOnline(small_yaw),
                (unsigned)big_yaw->measure.ecd, (unsigned)small_yaw->measure.ecd,
                (int)(small_position * 100.0f), (int)(small_target * 100.0f),
                (int)big_yaw->measure.total_angle, (int)total_target, (int)(yaw_cmd.yaw * 100.0f),
                (int)big_yaw->motor_controller.speed_PID.Output, (int)small_yaw->motor_controller.speed_PID.Output);
    }
    yaw_feedback.gimbal_imu_data = *yaw_imu;
    yaw_feedback.yaw_motor_single_round_angle = (uint16_t)big_yaw->measure.angle_single_round;
    yaw_feedback.pitch_motor_single_round_angle = 0u;
    PubPushMessage(yaw_pub, &yaw_feedback);
}
