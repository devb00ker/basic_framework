/**
 * @file dji_motor.h
 * @author neozng
 * @brief DJI智能电机头文件
 * @version 0.2
 * @date 2022-11-01
 *
 * @todo  1. 给不同的电机设置不同的低通滤波器惯性系数而不是统一使用宏
          2. 为M2006和M3508增加开环的零位校准函数,并在初始化时调用(根据用户配置决定是否调用)

 * @copyright Copyright (c) 2022 HNU YueLu EC all rights reserved
 *
 */

#ifndef POWER_CONTROL_H
#define POWER_CONTROL_H

#include "bsp_can.h"
#include "controller.h"
#include "motor_def.h"
#include "stdint.h"
#include "daemon.h"
#include "dji_motor.h"


DJIMotorInstance *PowerControlInit(Motor_Init_Config_s *config);

/**
 * @brief 电机功率控制,此时电机根据电机功率模型进行控制，不是直接的pid控制
 *
 * @param motor 电机实例指针
 * @param power 功率值
 */
void PowerControl(void);

/**
 * @brief 设置电机功率限制
 *
 * @param power_limit 功率限制值
 */
void SetPowerLimit(float power_limit);
/* RC selects new 95W common scaling; navigation retains pre-2026-12-30
 * referee/buffer budgets and the original per-wheel watt allocator. */
void SetPowerControlRemoteMode(uint8_t remote_mode);
/* 按PowerControlInit注册顺序：bit0 LF、bit1 RF、bit2 LB、bit3 RB。 */
uint32_t PowerControlFeedbackFaultMask(void);
typedef struct
{
    uint32_t tick_ms, feedback_fault_mask, saturated_mask;
    uint32_t power_limit_enabled; /* 0: budget_w is diagnostic only, no watt-based output derating. */
    uint32_t allocation_algorithm; /* 0: RC test bypass, 1: legacy navigation, 2: RC common scaling. */
    float budget_w, estimated_requested_w, allocation_ratio; /* RC: current scale; legacy nav: watt ratio. */
    float estimated_allocated_w; /* Float allocation before CAN quantization. */
    float estimated_applied_w; /* Model of final integer CAN currents, not measured input watts. */
    float target_rpm[4], actual_rpm[4], error_rpm[4];
    float pid_current[4], applied_current[4]; /* CAN原始电流指令，非安培 */
} PowerControl_Debug_s;
extern volatile PowerControl_Debug_s power_control_debug;
#endif // !DJI_MOTOR_H
