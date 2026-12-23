#ifndef GIMBAL_H
#define GIMBAL_H

#include <stdint.h>
#include "gimbal_scan.h"

typedef struct
{
    uint32_t sample_tick_ms;
    uint32_t big_yaw_sample_time_ms;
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
    float big_yaw_rate_degps;
    uint8_t navigation_hold_commanded;
    uint8_t hold_acquired;
    uint8_t hold_healthy;
    uint8_t hold_fault_latched;
    uint8_t big_yaw_online;
    uint8_t small_yaw_online;
    uint8_t pitch_online;
    uint8_t yaw_state;
    uint8_t pitch_state;
    uint8_t big_yaw_angle_valid;
    uint16_t reference_epoch;
    uint8_t imu_valid;
    uint8_t scan_recovering;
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

/* Updates the formal three-axis hold diagnostics. Dynamic navigation gating
 * consumes the big-yaw CAN angle separately from zero-position health. */
uint8_t GimbalNavigationHoldHealthy(void);
const volatile GimbalNavigationDiagnostics *GimbalNavigationGetDiagnostics(void);

/* Reserved local aim adapter. Submit only on a NEW, validated target packet;
 * do not refresh the timestamp by repeatedly submitting a cached target.
 * No vision UART/USB transport or firing command is enabled by this API. */
void GimbalSubmitAimTarget(float yaw_world_deg, float pitch_joint_deg, uint8_t valid);
void GimbalGetScanState(GimbalScanState *state);

#endif // GIMBAL_H
