#include "gimbal.h"

#include "bsp_log.h"
#include "daemon.h"
#include "dji_motor.h"
#include "gimbal_tuning.h"
#include "ins_task.h"
#include "message_center.h"
#include "robot_def.h"

typedef enum
{
    GIMBAL_STARTUP_WAIT_FEEDBACK = 0,
    GIMBAL_STARTUP_ACTIVE,
} GimbalStartupState_e;

static attitude_t *gimbal_imu_data;
static DJIMotorInstance *big_yaw_motor;
static Publisher_t *gimbal_pub;
static Subscriber_t *gimbal_sub;
static Gimbal_Upload_Data_s gimbal_feedback_data;
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;

static float big_yaw_target_deg;
static float last_yaw_command_deg;
static GimbalStartupState_e startup_state = GIMBAL_STARTUP_WAIT_FEEDBACK;
static uint32_t last_task_tick;
static uint32_t last_status_log_tick;

static float ClampFloat(float value, float lower, float upper)
{
    if (value < lower)
        return lower;
    if (value > upper)
        return upper;
    return value;
}

static uint8_t BigYawFeedbackValid(void)
{
    return (uint8_t)(big_yaw_motor->feed_cnt != 0u && DaemonIsOnline(big_yaw_motor->daemon));
}

static void InitializeBigYaw(Motor_Init_Config_s *config)
{
    config->can_init_config.can_handle = &hcan1;
    config->can_init_config.tx_id = 3u;
    config->motor_type = GM6020;

    config->controller_param_init_config.angle_PID.Kp = GIMBAL_BIG_YAW_ANGLE_KP;
    config->controller_param_init_config.angle_PID.Ki = 0.0f;
    config->controller_param_init_config.angle_PID.Kd = 0.0f;
    config->controller_param_init_config.angle_PID.DeadBand = 0.15f;
    config->controller_param_init_config.angle_PID.Improve = PID_Integral_Limit;
    config->controller_param_init_config.angle_PID.IntegralLimit = 0.0f;
    config->controller_param_init_config.angle_PID.MaxOut = GIMBAL_BIG_YAW_MAX_SPEED_DPS;

    config->controller_param_init_config.speed_PID.Kp = GIMBAL_BIG_YAW_SPEED_KP;
    config->controller_param_init_config.speed_PID.Ki = 0.0f;
    config->controller_param_init_config.speed_PID.Kd = 0.0f;
    config->controller_param_init_config.speed_PID.Improve = PID_Integral_Limit;
    config->controller_param_init_config.speed_PID.IntegralLimit = 0.0f;
    config->controller_param_init_config.speed_PID.MaxOut = GIMBAL_BIG_YAW_CURRENT_LIMIT;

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
    InitializeBigYaw(&motor_config);
    big_yaw_motor = DJIMotorInit(&motor_config);
    DJIMotorStop(big_yaw_motor);

    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}

static void BeginBigYawControl(void)
{
    big_yaw_target_deg = big_yaw_motor->measure.total_angle;
    last_yaw_command_deg = gimbal_cmd_recv.yaw;
    startup_state = GIMBAL_STARTUP_ACTIVE;
    DJIMotorEnable(big_yaw_motor);
    DJIMotorSetRef(big_yaw_motor, big_yaw_target_deg);
}

static void RunBigYawControl(float dt)
{
    const float command_delta = gimbal_cmd_recv.yaw - last_yaw_command_deg;
    const float max_target_step = GIMBAL_MANUAL_YAW_RATE_DPS * dt;
    const float target_step = ClampFloat(command_delta, -max_target_step, max_target_step);

    last_yaw_command_deg = gimbal_cmd_recv.yaw;
    big_yaw_target_deg += target_step;
    DJIMotorSetRef(big_yaw_motor, big_yaw_target_deg);
    DJIMotorEnable(big_yaw_motor);
}

static void UpdatePublishedFeedback(void)
{
    gimbal_feedback_data.gimbal_imu_data = *gimbal_imu_data;
    gimbal_feedback_data.yaw_motor_single_round_angle =
        (uint16_t)big_yaw_motor->measure.angle_single_round;
    PubPushMessage(gimbal_pub, &gimbal_feedback_data);
}

void GimbalTask(void)
{
    static uint8_t mode_was_active;
    const uint32_t now = HAL_GetTick();
    float dt = last_task_tick == 0u ? 0.005f : (float)(now - last_task_tick) * 0.001f;
    last_task_tick = now;
    dt = ClampFloat(dt, 0.001f, 0.02f);

    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);

    if ((uint32_t)(now - last_status_log_tick) >= 1000u)
    {
        last_status_log_tick = now;
        LOGINFO("[gimbal-test] mode=%d state=%d fb=%d stop=%d output=%d ecd=%u target=%d",
                (int)gimbal_cmd_recv.gimbal_mode, (int)startup_state,
                BigYawFeedbackValid(), (int)big_yaw_motor->stop_flag,
                (int)big_yaw_motor->motor_controller.speed_PID.Output,
                (unsigned)big_yaw_motor->measure.ecd, (int)big_yaw_target_deg);
    }

    if (gimbal_cmd_recv.gimbal_mode != GIMBAL_GYRO_MODE &&
        gimbal_cmd_recv.gimbal_mode != GIMBAL_AIM_MODE)
    {
        DJIMotorStop(big_yaw_motor);
        startup_state = GIMBAL_STARTUP_WAIT_FEEDBACK;
        mode_was_active = 0u;
        UpdatePublishedFeedback();
        return;
    }

    if (!BigYawFeedbackValid())
    {
        DJIMotorStop(big_yaw_motor);
        startup_state = GIMBAL_STARTUP_WAIT_FEEDBACK;
        mode_was_active = 0u;
        UpdatePublishedFeedback();
        return;
    }

    if (!mode_was_active || startup_state == GIMBAL_STARTUP_WAIT_FEEDBACK)
    {
        BeginBigYawControl();
        mode_was_active = 1u;
    }
    else
    {
        RunBigYawControl(dt);
    }

    UpdatePublishedFeedback();
}
