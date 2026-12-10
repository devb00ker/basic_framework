#ifndef GIMBAL_H
#define GIMBAL_H

#include <stdint.h>

typedef struct
{
    uint32_t sample_tick_ms;
    uint32_t big_yaw_feedback_age_ms;
    uint32_t small_yaw_feedback_age_ms;
    uint32_t pitch_feedback_age_ms;
    uint32_t big_yaw_violation_ms;
    int32_t big_yaw_error_cdeg;
    int32_t small_yaw_error_cdeg;
    int32_t pitch_error_cdeg;
    uint16_t big_yaw_ecd;
    uint16_t small_yaw_ecd;
    uint16_t pitch_ecd;
    uint8_t navigation_hold_commanded;
    uint8_t hold_acquired;
    uint8_t hold_healthy;
    uint8_t hold_fault_latched;
    uint8_t big_yaw_online;
    uint8_t small_yaw_online;
    uint8_t pitch_online;
    uint8_t yaw_state;
    uint8_t pitch_state;
} GimbalNavigationDiagnostics;

/**
 * @brief 初始化云台,会被RobotInit()调用
 * 
 */
void GimbalInit();

/**
 * @brief 云台任务
 * 
 */
void GimbalTask();

/* Navigation authorization requires all three formal gimbal loops online and
 * holding their calibrated mechanical zero positions. */
uint8_t GimbalNavigationHoldHealthy(void);
const volatile GimbalNavigationDiagnostics *GimbalNavigationGetDiagnostics(void);

#endif // GIMBAL_H
