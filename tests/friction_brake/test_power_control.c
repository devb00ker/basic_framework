#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
/* Real four-wheel driver, PID, CAN decoding/grouping and final sender. */
#include "../../modules/motor/power_control.c"

CAN_HandleTypeDef hcan1={1},hcan2={2};
static uint32_t tick=100;
static CANInstance test_can[4];
static DaemonInstance test_daemon[4];
static unsigned can_count,daemon_count;
static int16_t output_by_id[4];
uint32_t HAL_GetTick(void) { return tick; }
float DWT_GetDeltaT(uint32_t *counter) { ++*counter;return 0.001f; }
CANInstance *CANRegister(CAN_Init_Config_s *c)
{
    assert(can_count<4);
    CANInstance *p=&test_can[can_count++];
    p->id=c->id;p->can_handle=c->can_handle;p->tx_id=c->tx_id;p->rx_id=c->rx_id;
    return p;
}
DaemonInstance *DaemonRegister(Daemon_Init_Config_s *c)
{
    assert(daemon_count<4);
    DaemonInstance *d=&test_daemon[daemon_count++];
    d->reload_count=d->temp_count=c->reload_count;return d;
}
uint8_t DaemonIsOnline(DaemonInstance *d) { return d && d->temp_count>0; }
void DaemonReload(DaemonInstance *d) { d->temp_count=d->reload_count; }
void CANTransmit(CANInstance *p,float timeout)
{
    (void)timeout;
    assert(p->can_handle==&hcan1 && p->txconf.StdId==0x200);
    for (unsigned i=0;i<4;++i)
        output_by_id[i]=(int16_t)((uint16_t)p->tx_buff[2*i]<<8|p->tx_buff[2*i+1]);
}
void DJIMotorEnable(DJIMotorInstance *m) { m->stop_flag=MOTOR_ENALBED; }

static void fresh(DJIMotorInstance *m)
{
    memset(m->motor_can_instance->rx_buff,0,8);
    DecodeDJIMotor(m->motor_can_instance);
}
static void assert_all_zero(void)
{
    PowerControl();
    for (unsigned i=0;i<4;++i) assert(output_by_id[i]==0);
}

/* Independent double-precision model oracle, in rotor RPM/raw C620 current. */
static double model_total(const float current[4],const float rpm[4],unsigned mask)
{
    double sum=0;
    for (unsigned i=0;i<4;++i) if (mask&(1U<<i)) {
        const double c=current[i],r=rpm[i];
        const double p=1.23e-7*c*c+1.453e-7*r*r+
            ((20.0/16384.0)*0.3*(187.0/3591.0)/9.549296586)*r*c+4.081;
        sum+=fmax(0,p);
    }
    return sum;
}
static uint32_t random_state=0x97214U;
static float random_range(float scale)
{
    random_state=random_state*1664525U+1013904223U;
    return ((float)(random_state>>8)/16777216.0f*2-1)*scale;
}
static void test_allocator(void)
{
    float request[4]={5149.90625f,3871.913818359375f,-5721.29833984375f,-2674.897705078125f};
    float rpm[4]={-528,-461,-2501,-2654},out[4],pre,post;
    float scale=ChassisLimitPower(request,rpm,15,60,out,&pre,&post);
    /* Infantry regression: the retired per-wheel allocator could exceed budget. */
    assert(fabsf(pre-62.0980855f)<0.001f && post<=60.001f && post>59.98f);
    assert(scale>0 && scale<1);
    const float slow_request[4]={13140.4404296875f,-2895.01171875f,-13420.4365234375f,2734.2060546875f};
    const float slow_rpm[4]={2609,-97,-2528,79};
    scale=ChassisLimitPower(slow_request,slow_rpm,15,75,out,&pre,&post);
    assert(post<=75.001f && post>74.98f && scale>0 && scale<1);
    assert(fabsf(out[1])>100 && fabsf(out[3])>100); /* Slow wheels keep correction. */
    for (unsigned i=0;i<4;++i) assert(fabsf(out[i]/slow_request[i]-scale)<0.000001f);
    for (unsigned i=0;i<4;++i) { request[i]=100;rpm[i]=0; }
    scale=ChassisLimitPower(request,rpm,15,95,out,&pre,&post);
    assert(scale==1);
    for (unsigned i=0;i<4;++i) assert(out[i]==request[i]);
    for (unsigned run=0;run<30000;++run) {
        const unsigned mask=run%16;
        const float budget=1+(float)(run%95);
        for (unsigned i=0;i<4;++i) { request[i]=random_range(20000);rpm[i]=random_range(9000); }
        scale=ChassisLimitPower(request,rpm,(uint8_t)mask,budget,out,&pre,&post);
        const float zero[4]={0};
        assert(isfinite(pre) && isfinite(post) && scale>=0 && scale<=1);
        assert(fabs(model_total(out,rpm,mask)-post)<0.002);
        if (model_total(zero,rpm,mask)<=budget-0.001) assert(post<=budget+0.002f);
        else if (pre>budget && model_total(zero,rpm,mask)>budget+0.001) {
            for (unsigned i=0;i<4;++i) assert(out[i]==0);
            assert(scale==0 && post>budget);
        }
        for (unsigned i=0;i<4;++i) {
            const float clamped=fminf(15000,fmaxf(-15000,request[i]));
            assert(isfinite(out[i]) && out[i]*request[i]>=0 && fabsf(out[i])<=15000);
            if (mask&(1U<<i)) assert(fabsf(out[i]-clamped*scale)<0.002f);
            else assert(out[i]==0);
        }
    }
    request[0]=NAN;rpm[1]=NAN;
    ChassisLimitPower(request,rpm,7,95,out,&pre,&post);
    assert(out[0]==0 && out[1]==0 && out[3]==0 && isfinite(post));
}

static void drive_request(DJIMotorInstance *motors[4],const uint8_t ids[4],
                          const float request[4],const float rpm[4],float budget)
{
    float currents[4],zero[4]={0};
    for (unsigned i=0;i<4;++i) {
        DJIMotorInstance *m=motors[i];fresh(m);ClearWheelPID(&m->motor_controller.speed_PID);
        m->measure.speed_aps=rpm[i]*6;
        m->motor_settings.motor_reverse_flag=(i==0 || i==3) ? MOTOR_DIRECTION_REVERSE : MOTOR_DIRECTION_NORMAL;
        const float sign=(i==0 || i==3) ? -1.0f : 1.0f;
        m->motor_controller.pid_ref=sign*(rpm[i]+request[i]/20);
    }
    SetPowerLimit(budget);++tick;PowerControl();
    assert(power_control_debug.budget_w<=95 && power_control_debug.power_limit_enabled==CHASSIS_POWER_LIMIT_ENABLE);
    for (unsigned i=0;i<4;++i) {
        currents[i]=output_by_id[ids[i]-1];
        const float clamped=fminf(15000,fmaxf(-15000,power_control_debug.pid_current[i]));
        assert(fabsf(currents[i])<=15000 && currents[i]*clamped>=0);
        assert(fabsf(currents[i]-clamped*power_control_debug.allocation_ratio)<1.01f);
        assert(currents[i]==power_control_debug.applied_current[i]);
    }
    assert(fabs(model_total(currents,rpm,15)-power_control_debug.estimated_applied_w)<0.003);
#if CHASSIS_POWER_LIMIT_ENABLE
    if (model_total(zero,rpm,15)<=power_control_debug.budget_w-0.001) {
        assert(power_control_debug.estimated_allocated_w<=power_control_debug.budget_w+0.002f);
        /* CAN int16 truncation differs from float allocation by <1 current unit/wheel. */
        assert(model_total(currents,rpm,15)<=power_control_debug.budget_w+0.1);
    }
#else
    (void)zero;
    assert(power_control_debug.allocation_ratio==1);
#endif
}
int main(void)
{
    SetPowerControlRemoteMode(1);
    test_allocator();
    DJIMotorInstance *motors[4];
    const uint8_t ids[]={1,2,4,3};
    const float request[]={1000,-1000,2000,-2000};
    const float normal[]={15000,-15000,15000,-15000};
    for (unsigned i=0;i<4;++i) {
        Motor_Init_Config_s c={.motor_type=M3508,
            .can_init_config={.can_handle=&hcan1,.tx_id=ids[i]},
            .controller_setting_init_config={.outer_loop_type=SPEED_LOOP,.close_loop_type=SPEED_LOOP},
            .controller_param_init_config={.speed_PID={.Kp=20,.Ki=0,.MaxOut=15000,.IntegralLimit=3000}}};
        motors[i]=PowerControlInit(&c);assert(motors[i]);
        fresh(motors[i]);motors[i]->motor_controller.pid_ref=request[i];
    }
    const float budgets[]={1,20,50,95,100,150};
    for (unsigned b=0;b<sizeof(budgets)/sizeof(budgets[0]);++b) {
        SetPowerLimit(budgets[b]);++tick;PowerControl();
        assert(power_control_debug.power_limit_enabled==CHASSIS_POWER_LIMIT_ENABLE);
        assert(power_control_debug.estimated_requested_w>100);
        for (unsigned i=0;i<4;++i) {
            const int16_t actual=output_by_id[ids[i]-1];
            assert(abs(actual)<=15000);
            assert(power_control_debug.pid_current[i]==normal[i]);
            assert((float)actual*normal[i]>=0);
#if CHASSIS_POWER_LIMIT_ENABLE
            assert(fabsf((float)actual)<fabsf(normal[i]));
#else
            assert(actual==(int16_t)normal[i]);
#endif
        }
#if CHASSIS_POWER_LIMIT_ENABLE
        assert(power_control_debug.allocation_ratio<1);
#else
        assert(power_control_debug.allocation_ratio==1);
#endif
    }
    /* RC -> navigation -> RC: navigation keeps the original watt allocator. */
    for (unsigned i=0;i<4;++i) {
        DJIMotorInstance *m=motors[i];fresh(m);ClearWheelPID(&m->motor_controller.speed_PID);
        m->motor_controller.speed_PID.Kp=20;m->motor_controller.speed_PID.Ki=0;
        m->motor_controller.pid_ref=request[i];
    }
    SetPowerControlRemoteMode(0);SetPowerLimit(40);PowerControl();
    assert(power_control_debug.power_limit_enabled && power_control_debug.allocation_algorithm==1);
    assert(power_control_debug.allocation_ratio<1);
    for (unsigned i=0;i<4;++i) assert(abs(output_by_id[ids[i]-1])<15000);
    SetPowerLimit(150);assert(chassis_max_power==150);
    SetPowerControlRemoteMode(1);SetPowerLimit(100);PowerControl();
    assert(power_control_debug.budget_w==95);
#if CHASSIS_POWER_LIMIT_ENABLE
    assert(power_control_debug.power_limit_enabled && power_control_debug.allocation_ratio<1);
#endif
    const float slow_request[4]={13140.4404296875f,-2895.01171875f,-13420.4365234375f,2734.2060546875f};
    const float slow_rpm[4]={2609,-97,-2528,79};
    drive_request(motors,ids,slow_request,slow_rpm,95);
    assert(abs(output_by_id[ids[1]-1])>100 && abs(output_by_id[ids[3]-1])>100);
    for (unsigned run=0;run<2000;++run) {
        float current[4],rpm[4];
        for (unsigned i=0;i<4;++i) { current[i]=random_range(20000);rpm[i]=random_range(9000); }
        drive_request(motors,ids,current,rpm,run%2 ? 95 : 60);
    }
    /* Invalid SetPowerLimit calls return to the configured 95W default. */
    const float bad_budget[]={NAN,INFINITY,-1,0,201};
    for (unsigned i=0;i<sizeof(bad_budget)/sizeof(bad_budget[0]);++i) {
        SetPowerLimit(bad_budget[i]);assert(chassis_max_power==95);
    }
    /* Conditional integration must match this dt-aware PID, not infantry's
     * per-cycle Ki units. Its outward increment is rolled back on derating. */
    SetPowerLimit(95);
    for (unsigned i=0;i<4;++i) {
        DJIMotorInstance *m=motors[i];fresh(m);ClearWheelPID(&m->motor_controller.speed_PID);
        m->measure.speed_aps=0;m->motor_settings.motor_reverse_flag=MOTOR_DIRECTION_NORMAL;
        m->motor_controller.speed_PID.Kp=10;m->motor_controller.speed_PID.Ki=1000;
        m->motor_controller.pid_ref=1200;
    }
    PowerControl();
    for (unsigned i=0;i<4;++i) {
#if CHASSIS_POWER_LIMIT_ENABLE
        assert(motors[i]->motor_controller.speed_PID.Iout==0);
#else
        assert(fabsf(motors[i]->motor_controller.speed_PID.Iout-1200)<0.01f);
#endif
    }
    /* Current saturation and all-wheel fault veto survive the watt bypass. */
    for (unsigned i=0;i<4;++i) motors[i]->stop_flag=MOTOR_STOP;
    assert_all_zero();
    for (unsigned i=0;i<4;++i) motors[i]->stop_flag=MOTOR_ENALBED;
    motors[1]->daemon->temp_count=0;assert_all_zero();
    fresh(motors[1]);motors[2]->feed_cnt=0;assert_all_zero();
    fresh(motors[2]);motors[3]->measure.speed_aps=NAN;assert_all_zero();
    motors[3]->measure.speed_aps=0;fresh(motors[3]);
    motors[0]->motor_controller.pid_ref=NAN;PowerControl();
    assert(output_by_id[0]==0);
    assert(motors[0]->motor_controller.speed_PID.Iout==0);
    printf("PASS: infantry common scaling: 30000 signed model/ratio cases; actual PowerControl/PID/CAN limiter=%d, 2000 signed/reversed-wheel cases, 95W ceiling/fallback, slow-wheel correction, dt-aware antiwindup, 15000 current cap/STOP/feedback faults.\n",CHASSIS_POWER_LIMIT_ENABLE);
    return 0;
}
