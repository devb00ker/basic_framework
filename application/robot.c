#include "bsp_init.h"
#include "robot.h"
#include "robot_task.h"

// 编译warning,提醒开发者修改机器人参数
#ifndef ROBOT_DEF_PARAM_WARNING
#define ROBOT_DEF_PARAM_WARNING
#pragma message "check if you have configured the parameters in robot_def.h, IF NOT, please refer to the comments AND DO IT, otherwise the robot will have FATAL ERRORS!!!"
#endif // !ROBOT_DEF_PARAM_WARNING

#include "shoot.h"
#include "gimbal.h"
#include "chassis.h"
#include "robot_cmd.h"
#ifdef CBOARD_USB_NAVIGATION
#include "navigation_adapter.h"
#include "bsp_dwt.h"
#endif


void RobotInit()
{
    // 关闭中断,防止在初始化过程中发生中断
    // 请不要在初始化过程中使用中断和延时函数！
    // 若必须,则只允许使用DWT_Delay()
    __disable_irq();

    BSPInit();

    RobotCMDInit();

    ShootInit();
    ChassisInit();
    GimbalInit();
#ifdef CBOARD_USB_NAVIGATION
    NavigationAdapterInit();
#endif


    OSTaskInit(); // 创建基础任务

    // 初始化完成,开启中断
    __enable_irq();
}

void RobotTask()
{
#ifdef CBOARD_USB_NAVIGATION
    const uint64_t robot_start_us = DWT_GetTimeline_us();
#endif
    RobotCMDTask();
#ifdef CBOARD_USB_NAVIGATION
    /* RobotCMDTask samples the physical VT03 switch first, so the USB
     * authorization flag cannot report the previous switch position. */
    NavigationAdapterTask();
    RobotCMDRefreshNavigationCommand();
#endif
    ShootTask();
    ChassisTask();
    GimbalTask();
#ifdef CBOARD_USB_NAVIGATION
    NavigationAdapterRecordRobotLoop(robot_start_us, DWT_GetTimeline_us());
#endif

}
