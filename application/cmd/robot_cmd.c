// app
#include "robot_def.h"
#include "robot_cmd.h"
// module
#include "remote_control.h"
#include "ins_task.h"
#include "master_process.h"
#include "message_center.h"
#include "dji_motor.h"
#include "bmi088.h"
// bsp
#include "bsp_log.h"
#include "chassis_math.h"
#include "chassis_tuning.h"
#include "gimbal_tuning.h"

// 私有宏,自动将编码器转换成角度值
#define YAW_ALIGN_ANGLE (YAW_CHASSIS_ALIGN_ECD * ECD_ANGLE_COEF_DJI) // 对齐时的角度,0-360
#define PITCH_HORIZON_ANGLE (PITCH_HORIZON_ECD * ECD_ANGLE_COEF_DJI) // pitch水平时电机的角度,0-360

#define chassis_remote_ratio 10.0
#define chassis_power_buffer 2.0

/* cmd应用包含的模块实例指针和交互信息存储*/
static Publisher_t* chassis_cmd_pub; // 底盘控制消息发布者
static Subscriber_t* chassis_feed_sub; // 底盘反馈信息订阅者

static Chassis_Ctrl_Cmd_s chassis_cmd_send; // 发送给底盘应用的信息,包括控制信息和UI绘制相关
static Chassis_Upload_Data_s chassis_fetch_data; // 从底盘应用接收的反馈信息信息,底盘功率枪口热量与底盘运动状态等

static RC_ctrl_t* rc_data; // 遥控器数据,初始化时返回
static Vision_Recv_s* vision_recv_data; // 视觉接收数据指针,初始化时返回

static Publisher_t* gimbal_cmd_pub; // 云台控制消息发布者
static Subscriber_t* gimbal_feed_sub; // 云台反馈信息订阅者
static Gimbal_Ctrl_Cmd_s gimbal_cmd_send; // 传递给云台的控制信息
static Gimbal_Upload_Data_s gimbal_fetch_data; // 从云台获取的反馈信息

static Publisher_t* shoot_cmd_pub; // 发射控制消息发布者
static Subscriber_t* shoot_feed_sub; // 发射反馈信息订阅者
static Shoot_Ctrl_Cmd_s shoot_cmd_send; // 传递给发射的控制信息
static Shoot_Upload_Data_s shoot_fetch_data; // 从发射获取的反馈信息

static Robot_Status_e robot_state; // 机器人整体工作状态

void RobotCMDInit()
{
    rc_data = RemoteControlInit(&huart1); // VT03 UART接在C板UART2，对应STM32 USART1
    vision_recv_data = VisionInit(&huart1); // 当前VISION_USE_VCP模式使用USB虚拟串口，忽略此UART参数

    gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    shoot_cmd_pub = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    shoot_feed_sub = SubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));

    chassis_cmd_pub = PubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_feed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));

    gimbal_cmd_send.yaw = 0;
    gimbal_cmd_send.pitch = 0;
    gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;

    robot_state = ROBOT_READY; // 启动时机器人进入工作模式,后续加入所有应用初始化完成之后再进入
}

/**
 * @brief 根据gimbal app传回的当前电机角度计算和零位的误差
 *        单圈绝对角度的范围是0~360,说明文档中有图示
 */
static void CalcOffsetAngle()
{
    // 别名angle提高可读性,不然太长了不好看,虽然基本不会动这个函数
    static float angle;
    angle = gimbal_fetch_data.yaw_motor_single_round_angle; // 从云台获取的当前yaw电机单圈角度

    float offset_angle = angle - YAW_ALIGN_ANGLE; // 计算初步偏差
#if YAW_ECD_GREATER_THAN_4096
    if (angle > 180.0f + YAW_ALIGN_ANGLE)
        offset_angle -= 360.0f;
#else
    if (angle < YAW_ALIGN_ANGLE - 180.0f)
        offset_angle += 360.0f;
#endif
    chassis_cmd_send.offset_angle = offset_angle;
}

/**
 * @brief 控制输入为遥控器(调试时)的模式和控制量设置
 *
 */
static void RemoteControlSet()
{
    chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
    gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;

    shoot_cmd_send.bullet_speed = SMALL_AMU_15;
    shoot_cmd_send.shoot_rate = 25;
    // 对调左右摇杆功能：右摇杆控制云台，左摇杆控制底盘（非美国手映射）。
    int16_t yaw_stick = rc_data[TEMP].rc.rocker_r_;
    if (yaw_stick >= -CHASSIS_STICK_DEADBAND && yaw_stick <= CHASSIS_STICK_DEADBAND)
        yaw_stick = 0;
    gimbal_cmd_send.yaw -= ((float)yaw_stick / 660.0f) * GIMBAL_MANUAL_YAW_RATE_DPS * 0.005f;
#if 0 // Pitch input disabled during coordinated yaw testing.
    int16_t pitch_stick = rc_data[TEMP].rc.rocker_r1;
    if (pitch_stick >= -CHASSIS_STICK_DEADBAND && pitch_stick <= CHASSIS_STICK_DEADBAND)
        pitch_stick = 0;
    // Restore the previous stick direction; encoder feedback polarity is unchanged.
    gimbal_cmd_send.pitch -= ((float)pitch_stick / 660.0f) * GIMBAL_MANUAL_PITCH_RATE_DPS * 0.005f;
#endif
    int16_t stick_x = rc_data[TEMP].rc.rocker_l_;
    int16_t stick_y = rc_data[TEMP].rc.rocker_l1;
    if (stick_x >= -CHASSIS_STICK_DEADBAND && stick_x <= CHASSIS_STICK_DEADBAND) stick_x = 0;
    if (stick_y >= -CHASSIS_STICK_DEADBAND && stick_y <= CHASSIS_STICK_DEADBAND) stick_y = 0;
    chassis_cmd_send.vx = 20.0f * chassis_remote_ratio * (float)stick_x;
    chassis_cmd_send.vy = -20.0f * chassis_remote_ratio * (float)stick_y;
    ChassisLimitVector(&chassis_cmd_send.vx, &chassis_cmd_send.vy, 20.0f * chassis_remote_ratio * 660.0f);

    /* 当前版本禁用自瞄，云台始终由右摇杆手动控制。 */

    /* Safe hold-to-run mapping: custom-left enables friction; trigger feeds only while held. */
    if (rc_data[TEMP].rc.custom_button_left)
    {
        shoot_cmd_send.friction_mode = FRICTION_ON;
        shoot_cmd_send.shoot_mode = SHOOT_ON;
        shoot_cmd_send.load_mode = rc_data[TEMP].rc.trigger_button ? LOAD_BURSTFIRE : LOAD_STOP;
    }
    else
    {
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
    }

    if (rc_data[TEMP].rc.dial > 400 || rc_data[TEMP].rc.dial < -400)
    {
        chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
    }
    else
    {
        chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
    }
}

/**
 * @brief 控制输入为键鼠的模式和控制量设置
 *
 */
static void MouseKeyControlSet()
{
    chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
    gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    // 键鼠模式进入时默认关闭发射机构；只有 F 开启摩擦轮后才使能发射电机。
    shoot_cmd_send.shoot_mode= SHOOT_OFF;
    shoot_cmd_send.bullet_speed=SMALL_AMU_15;//default in switch start
    shoot_cmd_send.shoot_rate=100;//若为0拨弹盘设置为0
    //根据实际调整上两参数，调试用

    // 底盘和云台控制可能需要添加系数
    /************************* chassis&gimbal ************************/
    chassis_cmd_send.vx = -(float)((rc_data[TEMP].key[KEY_PRESS].a - rc_data[TEMP].key[KEY_PRESS].d)*(25*chassis_remote_ratio * 660));
    // 当前底盘坐标定义下，W 为前进、S 为后退。
    chassis_cmd_send.vy = -(float)((rc_data[TEMP].key[KEY_PRESS].w - rc_data[TEMP].key[KEY_PRESS].s)*(25*chassis_remote_ratio * 660));
    ChassisLimitVector(&chassis_cmd_send.vx, &chassis_cmd_send.vy, 25.0f * chassis_remote_ratio * 660.0f);
    gimbal_cmd_send.yaw -= (float)rc_data[TEMP].mouse.x * 0.05f;
    // gimbal_cmd_send.pitch -= (float)rc_data[TEMP].mouse.y * 0.01f; // Pitch disabled.

    // Q 使用按下次数切换小陀螺，而不是要求一直按住。
    if(rc_data[TEMP].key_count[KEY_PRESS][Key_Q] % 2U){
        chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
    }
    else {
        chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
    }
    /* 当前版本禁用自瞄，鼠标右键不再接管云台。 */
    /************************* 摩擦轮 ************************/
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_F] % 2)
    {
    // F键开关摩擦轮
    case 0:
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        break;
    default:
        shoot_cmd_send.friction_mode = FRICTION_ON;
        break;
    }
    // 摩擦轮关闭时同时关闭发射机构，避免进入 S 挡后电机被无条件使能。
    shoot_cmd_send.shoot_mode = (shoot_cmd_send.friction_mode == FRICTION_ON) ? SHOOT_ON : SHOOT_OFF;
    /************************* load(constrain: friction on) ************************/
    /* 禁用自瞄和 LOAD_1_BULLET：摩擦轮开启后，鼠标左键只执行手动连发。 */
    if (shoot_cmd_send.friction_mode == FRICTION_ON && rc_data[TEMP].mouse.press_l != 0U)
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
    else
        shoot_cmd_send.load_mode = LOAD_STOP;
    /**************************超级电容 shift 加速*************************/
    if (rc_data[TEMP].key[KEY_PRESS].shift)
    {
        chassis_cmd_send.vx *= chassis_power_buffer;
        chassis_cmd_send.vy *= chassis_power_buffer;
    }
}

/**
 * @brief  遥控器离线后紧急停止
 *
 */
static void EmergencyHandler()
{
    // 遥控器离线或者右侧开关状态[上]
    if (!RemoteControlIsOnline() || switch_is_up(rc_data[TEMP].rc.switch_right) || robot_state == ROBOT_STOP)
    {
        robot_state = ROBOT_STOP;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
        LOGERROR("[CMD] emergency stop!");
    }
    // 遥控器在线且右侧开关状态不为[上]
    if (RemoteControlIsOnline() && !switch_is_up(rc_data[TEMP].rc.switch_right))
    {
        robot_state = ROBOT_READY;
        LOGINFO("[CMD] reinstate, robot ready");
    }
}

static void ControlTask()
{
    // 根据遥控器右侧开关,确定当前使用的控制模式为遥控器调试还是键鼠
    if (switch_is_mid(rc_data[TEMP].rc.switch_right))
    {
        // 遥控器右侧开关状态为[中]，遥控器控制
        RemoteControlSet();
    }
    else if (switch_is_down(rc_data[TEMP].rc.switch_right))
    {
        // 遥控器右侧开关状态为[下]，键鼠控制
        MouseKeyControlSet();
    }

    // Cumulative pitch commands are not joint angles. The gimbal applies the
    // actual encoder soft limits, consuming blocked input at either endpoint.
}

static void PublishMessageTask()
{
    // 设置视觉发送数据,还需增加加速度和角速度数据
    RefereeSetAttribute(
        chassis_fetch_data.current_HP,
        chassis_fetch_data.stage_remain_time,
        chassis_fetch_data.game_progress,
        chassis_fetch_data.current_enemy_sentry_hp,
        chassis_fetch_data.current_enemy_base_hp,
        chassis_fetch_data.current_shield_hp,
        chassis_fetch_data.current_base_hp
    );
    VisionSetFlag(chassis_fetch_data.enemy_color, VISION_MODE_AIM, chassis_fetch_data.bullet_speed);
    SlamSetAttribute(chassis_fetch_data.real_vx, chassis_fetch_data.real_vy, gimbal_fetch_data.gimbal_imu_data.Gyro[2]);
    VisionSetAttribute(gimbal_cmd_send.yaw, -gimbal_cmd_send.pitch, 0.0f, 1.0f);

    PubPushMessage(chassis_cmd_pub, (void*)&chassis_cmd_send);
    PubPushMessage(shoot_cmd_pub, (void*)&shoot_cmd_send);
    PubPushMessage(gimbal_cmd_pub, (void*)&gimbal_cmd_send);
}

/* 机器人核心控制任务,200Hz频率运行(必须高于视觉发送频率) */
void RobotCMDTask()
{
    SubGetMessage(chassis_feed_sub, (void*)&chassis_fetch_data);
    SubGetMessage(shoot_feed_sub, &shoot_fetch_data);
    SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data);

    // 根据gimbal的反馈值计算云台和底盘正方向的夹角,不需要传参,通过static私有变量完成
    CalcOffsetAngle();

    ControlTask();

    EmergencyHandler(); // 处理模块离线和遥控器急停等紧急情况

    PublishMessageTask();
}
