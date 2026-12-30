#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef GENERATE_COMPAT_BASELINE
#include "navigation_power_baseline.c"
#else
#include "../../modules/motor/power_control.c"
#endif

/* Compare actual legacy navigation PID -> watt allocator -> final CAN bytes.
 * Golden hash generated from git fadbff8's unmodified power_control.c. */
CAN_HandleTypeDef hcan1={1},hcan2={2};
static CANInstance buses[4];
static DaemonInstance daemons[4];
static unsigned bus_count,daemon_count;
static uint32_t tick=100,seed=0x97214U,hash=2166136261U;
uint32_t HAL_GetTick(void) { return tick; }
float DWT_GetDeltaT(uint32_t *counter) { ++*counter;return 0.001f; }
CANInstance *CANRegister(CAN_Init_Config_s *c)
{
    CANInstance *p=&buses[bus_count++];
    p->id=c->id;p->can_handle=c->can_handle;p->tx_id=c->tx_id;p->rx_id=c->rx_id;
    return p;
}
DaemonInstance *DaemonRegister(Daemon_Init_Config_s *c)
{
    DaemonInstance *p=&daemons[daemon_count++];
    p->reload_count=p->temp_count=c->reload_count;return p;
}
uint8_t DaemonIsOnline(DaemonInstance *d) { return d && d->temp_count>0; }
void DaemonReload(DaemonInstance *d) { d->temp_count=d->reload_count; }
void DJIMotorEnable(DJIMotorInstance *m) { m->stop_flag=MOTOR_ENALBED; }
void CANTransmit(CANInstance *p,float timeout)
{
    (void)timeout;assert(p->can_handle==&hcan1 && p->txconf.StdId==0x200);
    for (unsigned i=0;i<8;++i) { hash^=p->tx_buff[i];hash*=16777619U; }
}
static float random_range(float range)
{
    seed=seed*1664525U+1013904223U;
    return ((float)(seed>>8)/16777216.0f*2-1)*range;
}
int main(void)
{
    DJIMotorInstance *motors[4];
    const uint8_t ids[4]={1,2,4,3};
    const float budgets[]={1,20,40,60,95,100,150,200,0,-1,201,NAN,INFINITY};
#ifndef GENERATE_COMPAT_BASELINE
    SetPowerControlRemoteMode(0);
#endif
    for (unsigned i=0;i<4;++i) {
        Motor_Init_Config_s config={.motor_type=M3508,
            .can_init_config={.can_handle=&hcan1,.tx_id=ids[i]},
            .controller_setting_init_config={.outer_loop_type=SPEED_LOOP,.close_loop_type=SPEED_LOOP,
                .motor_reverse_flag=(i==0 || i==3) ? MOTOR_DIRECTION_REVERSE : MOTOR_DIRECTION_NORMAL},
            .controller_param_init_config={.speed_PID={.Kp=20,.MaxOut=15000,.IntegralLimit=3000}}};
        motors[i]=PowerControlInit(&config);assert(motors[i]);
    }
    for (unsigned run=0;run<4096;++run) {
        for (unsigned i=0;i<4;++i) {
            DJIMotorInstance *m=motors[i];
            memset(m->motor_can_instance->rx_buff,0,8);DecodeDJIMotor(m->motor_can_instance);
            m->measure.speed_aps=random_range(9000)*6;
            m->motor_controller.pid_ref=random_range(9000);
            m->stop_flag=run%17==0 && i==run%4 ? MOTOR_STOP : MOTOR_ENALBED;
        }
        SetPowerLimit(budgets[run%(sizeof(budgets)/sizeof(budgets[0]))]);
        ++tick;PowerControl();
    }
#ifdef GENERATE_COMPAT_BASELINE
    printf("BASELINE navigation CAN hash: %08X\n",(unsigned)hash);
#else
    assert(hash==0x9A031C06U);
    printf("PASS: 4096 navigation PID/power/CAN cases byte-identical to pre-today git fadbff8: %08X.\n",(unsigned)hash);
#endif
    return 0;
}
