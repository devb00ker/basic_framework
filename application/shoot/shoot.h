#ifndef SHOOT_H
#define SHOOT_H

#include <stdint.h>
typedef struct {
    uint32_t tick_ms,brake_start_ms,generation;
    uint8_t running,feedback_valid,brake_mask;
    float raw_rpm[2],output_current[2]; /* Native motor sign / C620 raw command. */
} ShootFrictionDebug;
extern volatile ShootFrictionDebug shoot_friction_debug;

/**
 * @brief 发射初始化,会被RobotInit()调用
 * 
 */
void ShootInit();

/**
 * @brief 发射任务
 * 
 */
void ShootTask();

#endif // SHOOT_H
