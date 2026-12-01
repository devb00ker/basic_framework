#include "gimbal.h"

#include "bsp_log.h"
#include "daemon.h"
#include "dji_motor.h"
#include "gimbal_tuning.h"
#include "ins_task.h"
#include "message_center.h"
#include "robot_def.h"

#include <math.h>

typedef enum
{
    GIMBAL_STARTUP_WAIT_FEEDBACK = 0,
    GIMBAL_STARTUP_HOME_SMALL_YAW,
    GIMBAL_STARTUP_ACTIVE,
    GIMBAL_STARTUP_SMALL_YAW_FAULT,
} GimbalStartupState_e;

static attitude_t *gimbal_imu_data;
static DJIMotorInstance *small_yaw_motor;
static Publisher_t *gimbal_pub;
static Subscriber_t *gimbal_sub;
static Gimbal_Upload_Data_s gimbal_feedback_data;
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;

static GimbalStartupState_e startup_state = GIMBAL_STARTUP_WAIT_FEEDBACK;
static float small_yaw_position_deg;
static float small_yaw_zero_total_deg;
static float small_yaw_target_deg;
static float small_yaw_soft_min_deg;
static float small_yaw_soft_max_deg;
static float small_yaw_hard_min_deg;
static float small_yaw_hard_max_deg;
static float last_yaw_command_deg;
static uint32_t last_task_tick;
static uint32_t last_status_log_tick;
static uint8_t small_yaw_fault_reported;

static int16_t WrappedEncoderDelta(uint16_t ecd, uint16_t reference)
{
    int32_t delta = (int32_t)ecd - (int32_t)reference;

    if (delta > 4096)
        delta -= 8192;
    else if (delta < -4096)
        delta += 8192;
    return (int16_t)delta;
}

static float ClampFloat(float value, float lower, float upper)
{
    if (value < lower)
        return lower;
    if (value > upper)
        return upper;
    return value;
}

static uint8_t SmallYawFeedbackValid(void)
{
    return (uint8_t)(small_yaw_motor->feed_cnt != 0u && DaemonIsOnline(small_yaw_motor->daemon));
}

static void UpdateSmallYawFeedback(void)
{
    const int16_t delta = WrappedEncoderDelta(small_yaw_motor->measure.ecd, SMALL_YAW_ZERO_ECD);
    small_yaw_position_deg = (float)delta * GIMBAL_ENCODER_DEG_PER_COUNT;
}

static uint8_t SmallYawWithinHardRange(void)
{
    const float tolerance = (float)SMALL_YAW_HARD_LIMIT_TOLERANCE_COUNTS * GIMBAL_ENCODER_DEG_PER_COUNT;
    return (uint8_t)(small_yaw_position_deg >= small_yaw_hard_min_deg - tolerance &&
                     small_yaw_position_deg <= small_yaw_hard_max_deg + tolerance);
}

static void SetSmallYawTarget(float target_deg)
{
    DJIMotorSetRef(small_yaw_motor, small_yaw_zero_total_deg + target_deg);
}

static void InitializeSmallYaw(Motor_Init_Config_s *config)
{
    config->can_init_config.can_handle = &hcan2;
    config->can_init_config.tx_id = 2u;
    config->motor_type = GM6020;

    config->controller_param_init_config.angle_PID.Kp = GIMBAL_SMALL_YAW_ANGLE_KP;
    config->controller_param_init_config.angle_PID.Ki = 0.0f;
    config->controller_param_init_config.angle_PID.Kd = 0.0f;
    config->controller_param_init_config.angle_PID.DeadBand = 0.15f;
    config->controller_param_init_config.angle_PID.Improve = PID_Integral_Limit;
    config->controller_param_init_config.angle_PID.IntegralLimit = 0.0f;
    config->controller_param_init_config.angle_PID.MaxOut = GIMBAL_SMALL_YAW_MAX_SPEED_DPS;

    config->controller_param_init_config.speed_PID.Kp = GIMBAL_SMALL_YAW_SPEED_KP;
    config->controller_param_init_config.speed_PID.Ki = 0.0f;
    config->controller_param_init_config.speed_PID.Kd = 0.0f;
    config->controller_param_init_config.speed_PID.Improve = PID_Integral_Limit;
    config->controller_param_init_config.speed_PID.IntegralLimit = 0.0f;
    config->controller_param_init_config.speed_PID.MaxOut = GIMBAL_SMALL_YAW_CURRENT_LIMIT;

    config->controller_setting_init_config.angle_feedback_source = MOTOR_FEED;
    config->controller_setting_init_config.speed_feedback_source = MOTOR_FEED;
    config->controller_setting_init_config.outer_loop_type = ANGLE_LOOP;
    config->controller_setting_init_config.close_loop_type = ANGLE_LOOP | SPEED_LOOP;
    config->controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    config->controller_setting_init_config.feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL;
}

void GimbalInit(void)
{
    Motor_Init_Config_s motor_config = {0};

    gimbal_imu_data = INS_Init();
    InitializeSmallYaw(&motor_config);
    small_yaw_motor = DJIMotorInit(&motor_config);
    DJIMotorStop(small_yaw_motor);

    small_yaw_soft_min_deg = (float)WrappedEncoderDelta(SMALL_YAW_SOFT_CW_ECD, SMALL_YAW_ZERO_ECD) *
                             GIMBAL_ENCODER_DEG_PER_COUNT;
    small_yaw_soft_max_deg = (float)WrappedEncoderDelta(SMALL_YAW_SOFT_CCW_ECD, SMALL_YAW_ZERO_ECD) *
                             GIMBAL_ENCODER_DEG_PER_COUNT;
    small_yaw_hard_min_deg = -(float)SMALL_YAW_HARD_CW_DELTA_COUNTS * GIMBAL_ENCODER_DEG_PER_COUNT;
    small_yaw_hard_max_deg = (float)SMALL_YAW_HARD_CCW_DELTA_COUNTS * GIMBAL_ENCODER_DEG_PER_COUNT;

    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}

static void BeginSmallYawHoming(void)
{
    UpdateSmallYawFeedback();
    if (!SmallYawWithinHardRange())
    {
        startup_state = GIMBAL_STARTUP_SMALL_YAW_FAULT;
        small_yaw_fault_reported = 0u;
        return;
    }

    small_yaw_zero_total_deg = small_yaw_motor->measure.total_angle - small_yaw_position_deg;
    small_yaw_target_deg = 0.0f;
    last_yaw_command_deg = gimbal_cmd_recv.yaw;
    small_yaw_motor->motor_controller.angle_PID.MaxOut = GIMBAL_SMALL_YAW_HOME_MAX_SPEED_DPS;
    startup_state = GIMBAL_STARTUP_HOME_SMALL_YAW;
    DJIMotorEnable(small_yaw_motor);
    SetSmallYawTarget(0.0f);
}

static void RunSmallYawHoming(void)
{
    UpdateSmallYawFeedback();
    if (!SmallYawWithinHardRange())
    {
        DJIMotorStop(small_yaw_motor);
        startup_state = GIMBAL_STARTUP_SMALL_YAW_FAULT;
        small_yaw_fault_reported = 0u;
        return;
    }

    DJIMotorEnable(small_yaw_motor);
    SetSmallYawTarget(0.0f);
    // Entering the zero window is enough to release manual control.
    if (fabsf(small_yaw_position_deg) <= SMALL_YAW_HOME_TOLERANCE_DEG)
    {
        small_yaw_motor->motor_controller.angle_PID.MaxOut = GIMBAL_SMALL_YAW_MAX_SPEED_DPS;
        small_yaw_target_deg = 0.0f;
        last_yaw_command_deg = gimbal_cmd_recv.yaw;
        startup_state = GIMBAL_STARTUP_ACTIVE;
        LOGINFO("[small-yaw] homing complete; remote control enabled, ecd=%u",
                (unsigned)small_yaw_motor->measure.ecd);
    }
}

static void RunSmallYawControl(float dt)
{
    const float command_delta = gimbal_cmd_recv.yaw - last_yaw_command_deg;
    const float max_target_step = GIMBAL_MANUAL_YAW_RATE_DPS * dt;
    const float target_step = ClampFloat(command_delta, -max_target_step, max_target_step);

    last_yaw_command_deg = gimbal_cmd_recv.yaw;
    small_yaw_target_deg = ClampFloat(small_yaw_target_deg + target_step,
                                      small_yaw_soft_min_deg, small_yaw_soft_max_deg);
    DJIMotorEnable(small_yaw_motor);
    SetSmallYawTarget(small_yaw_target_deg);
}

static void UpdatePublishedFeedback(void)
{
    gimbal_feedback_data.gimbal_imu_data = *gimbal_imu_data;
    gimbal_feedback_data.yaw_motor_single_round_angle =
        (uint16_t)small_yaw_motor->measure.angle_single_round;
    gimbal_feedback_data.pitch_motor_single_round_angle = 0u;
    PubPushMessage(gimbal_pub, &gimbal_feedback_data);
}

void GimbalTask(void)
{
    const uint32_t now = HAL_GetTick();
    float dt = last_task_tick == 0u ? 0.005f : (float)(now - last_task_tick) * 0.001f;
    last_task_tick = now;
    dt = ClampFloat(dt, 0.001f, 0.02f);

    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);

    UpdateSmallYawFeedback();
    if ((uint32_t)(now - last_status_log_tick) >= 1000u)
    {
        last_status_log_tick = now;
        // RTT printf does not support floating point: angles/speed use hundredths.
        LOGINFO("[small-yaw] mode=%d state=%d fb=%d enable=%d ecd=%u pos_cdeg=%d target_cdeg=%d speed_cdps=%d input_cdeg=%d output=%d",
                (int)gimbal_cmd_recv.gimbal_mode, (int)startup_state,
                SmallYawFeedbackValid(), (int)small_yaw_motor->stop_flag,
                (unsigned)small_yaw_motor->measure.ecd, (int)(small_yaw_position_deg * 100.0f),
                (int)(small_yaw_target_deg * 100.0f), (int)(small_yaw_motor->measure.speed_aps * 100.0f),
                (int)(gimbal_cmd_recv.yaw * 100.0f),
                (int)small_yaw_motor->motor_controller.speed_PID.Output);
    }

    if (!SmallYawFeedbackValid())
    {
        DJIMotorStop(small_yaw_motor);
        if (startup_state != GIMBAL_STARTUP_SMALL_YAW_FAULT)
            startup_state = GIMBAL_STARTUP_WAIT_FEEDBACK;
        UpdatePublishedFeedback();
        return;
    }

    if (gimbal_cmd_recv.gimbal_mode != GIMBAL_GYRO_MODE &&
        gimbal_cmd_recv.gimbal_mode != GIMBAL_AIM_MODE)
    {
        DJIMotorStop(small_yaw_motor);
        UpdatePublishedFeedback();
        return;
    }

    if (startup_state == GIMBAL_STARTUP_WAIT_FEEDBACK)
        BeginSmallYawHoming();

    if ((startup_state == GIMBAL_STARTUP_HOME_SMALL_YAW || startup_state == GIMBAL_STARTUP_ACTIVE) &&
        !SmallYawWithinHardRange())
    {
        DJIMotorStop(small_yaw_motor);
        startup_state = GIMBAL_STARTUP_SMALL_YAW_FAULT;
        small_yaw_fault_reported = 0u;
    }

    if (startup_state == GIMBAL_STARTUP_HOME_SMALL_YAW)
        RunSmallYawHoming();
    else if (startup_state == GIMBAL_STARTUP_ACTIVE)
        RunSmallYawControl(dt);
    else if (startup_state == GIMBAL_STARTUP_SMALL_YAW_FAULT)
    {
        DJIMotorStop(small_yaw_motor);
        if (!small_yaw_fault_reported)
        {
            LOGERROR("[gimbal-test] small yaw outside calibrated hard range; homing disabled");
            small_yaw_fault_reported = 1u;
        }
    }

    UpdatePublishedFeedback();
}
