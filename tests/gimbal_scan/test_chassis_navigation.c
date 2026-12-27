#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "../../application/chassis/chassis.c"

CAN_HandleTypeDef hcan1={1},hcan2={2};
UART_HandleTypeDef huart6;
volatile PowerControl_Debug_s power_control_debug;
static DJIMotorInstance test_motors[4];
static unsigned motor_count;
static uint32_t test_tick=100,test_fault;
static Chassis_Ctrl_Cmd_s test_command;
static referee_info_t test_referee;
static Publisher_t test_pub;
static Subscriber_t test_sub;
static float test_peak_rpm;

uint32_t HAL_GetTick(void) { return test_tick; }
DJIMotorInstance *PowerControlInit(Motor_Init_Config_s *config)
{
    assert(motor_count<4);
    DJIMotorInstance *m=&test_motors[motor_count++];
    m->motor_settings=config->controller_setting_init_config;
    m->motor_controller.speed_PID.MaxOut=config->controller_param_init_config.speed_PID.MaxOut;
    return m;
}
uint32_t PowerControlFeedbackFaultMask(void) { return test_fault; }
void SetPowerLimit(float budget) { assert(isfinite(budget) && budget>0); }
void DJIMotorSetRef(DJIMotorInstance *m,float r) { m->motor_controller.pid_ref=r; }
void DJIMotorStop(DJIMotorInstance *m) { m->stop_flag=MOTOR_STOP; }
void DJIMotorEnable(DJIMotorInstance *m) { m->stop_flag=MOTOR_ENALBED; }
referee_info_t *UITaskInit(UART_HandleTypeDef *u,Referee_Interactive_info_t *d)
{ (void)u;(void)d;return &test_referee; }
void RefereeGetPowerSnapshot(RefereePowerSnapshot *s) { memset(s,0,sizeof(*s)); }
Publisher_t *PubRegister(char *name,uint8_t size)
{ (void)name;(void)size;return &test_pub; }
Subscriber_t *SubRegister(char *name,uint8_t size)
{ (void)name;(void)size;return &test_sub; }
uint8_t SubGetMessage(Subscriber_t *s,void *data)
{ (void)s;*(Chassis_Ctrl_Cmd_s *)data=test_command;return 1; }
uint8_t PubPushMessage(Publisher_t *p,void *data) { (void)p;(void)data;return 1; }

static void run_command(float forward,float left,float turn,float gimbal_angle)
{
    test_command=(Chassis_Ctrl_Cmd_s){.chassis_mode=CHASSIS_NAVIGATION,
        .body_velocity_si=1,.vx=forward,.vy=left,.wz=turn,.offset_angle=gimbal_angle};
    test_tick+=5;
    ChassisTask();
    assert(chassis_debug.command_invalid==0);
    assert(fabsf(chassis_debug.command_body_vx-forward)<0.000001f);
    assert(fabsf(chassis_debug.command_body_vy-left)<0.000001f);
    assert(fabsf(chassis_debug.ramp_wz-turn)<0.000001f);
    assert(chassis_debug.translation_scale==1 && chassis_debug.spin_scale==1 &&
           chassis_debug.wheel_scale==1);
    const float k=60.0f*19.0f/(2.0f*PI*0.0775f*sqrtf(2.0f)),r=0.4145f*turn;
    const float expected[]={k*(-forward+left+r),k*(-forward-left-r),
                            k*(forward+left-r),k*(forward-left+r)};
    for (unsigned i=0;i<4;++i) {
        const float actual=test_motors[i].motor_controller.pid_ref;
        assert(test_motors[i].stop_flag==MOTOR_ENALBED);
        assert(fabsf(actual-expected[i])<0.003f);
        assert(fabsf(actual)<=CHASSIS_WHEEL_MAX_RPM);
        test_peak_rpm=fmaxf(test_peak_rpm,fabsf(actual));
    }
}

int main(void)
{
    ChassisInit();assert(motor_count==4);
    assert(test_motors[0].motor_settings.motor_reverse_flag==MOTOR_DIRECTION_REVERSE);
    assert(test_motors[1].motor_settings.motor_reverse_flag==MOTOR_DIRECTION_NORMAL);
    assert(test_motors[2].motor_settings.motor_reverse_flag==MOTOR_DIRECTION_NORMAL);
    assert(test_motors[3].motor_settings.motor_reverse_flag==MOTOR_DIRECTION_REVERSE);
    const float speeds[]={0,0.2f,CHASSIS_NAV_MAX_SPEED_MPS};
    for (unsigned angle=0;angle<360;++angle) for (unsigned j=0;j<3;++j)
        for (int spin=-1;spin<=1;++spin) {
            const float rad=(float)angle*DEGREE_2_RAD;
            run_command(speeds[j]*cosf(rad),speeds[j]*sinf(rad),(float)spin*3.01559f,
                        (float)angle+137.0f);
        }
    /* Jetson transforms a fixed odom-forward velocity into rotating body XY.
     * The production task must not apply the gimbal angle a second time. */
    for (unsigned i=0;i<2400;++i) {
        const float heading=(float)i*3.01559f*0.005f;
        run_command(0.4f*cosf(heading),-0.4f*sinf(heading),3.01559f,heading*RAD_2_DEGREE+83);
        const float body_x=chassis_debug.command_body_vx,body_y=chassis_debug.command_body_vy;
        assert(fabsf(cosf(heading)*body_x-sinf(heading)*body_y-0.4f)<0.000001f);
        assert(fabsf(sinf(heading)*body_x+cosf(heading)*body_y)<0.000001f);
    }
    /* Compare the actual remote CHASSIS_ROTATE path at equivalent SI motion.
     * Remote inputs are muzzle-frame legacy units; navigation inputs are body SI. */
    const float legacy_per_mps=60.0f*19.0f*1000.0f/(2.0f*PI);
    const float headings[]={0,45,90,180};
    for (unsigned speed_case=0;speed_case<3;++speed_case)
    for (unsigned direction=0;direction<8;++direction) for (unsigned h=0;h<4;++h) {
        /* Live input-mode changes pass through the authorization stop; the two
         * modes use different numeric units and must not share an old ramp. */
        test_command.chassis_mode=CHASSIS_ZERO_FORCE;
        test_tick+=5;ChassisTask();
        const float a=(float)direction*45.0f*DEGREE_2_RAD;
        const float speed=speed_case==0 ? 0.2f : speed_case==1 ? 0.4f : CHASSIS_NAV_MAX_SPEED_MPS;
        const float forward=speed*cosf(a),left=speed*sinf(a);
        run_command(forward,left,CHASSIS_NAV_MAX_YAW_RATE_RADPS,headings[h]);
        float nav_wheel[4];
        for (unsigned i=0;i<4;++i) nav_wheel[i]=test_motors[i].motor_controller.pid_ref;
        const float phi=headings[h]*DEGREE_2_RAD;
        const float body_x=-left*legacy_per_mps,body_y=-forward*legacy_per_mps;
        test_command=(Chassis_Ctrl_Cmd_s){.chassis_mode=CHASSIS_ROTATE,
            .muzzle_heading_valid=1,.camera_yaw_load=0,.offset_angle=headings[h],
            .vx=body_x*cosf(phi)-body_y*sinf(phi),
            .vy=body_x*sinf(phi)+body_y*cosf(phi)};
        for (unsigned n=0;n<500;++n) { test_tick+=5;ChassisTask(); }
        for (unsigned i=0;i<4;++i)
            assert(fabsf(test_motors[i].motor_controller.pid_ref-nav_wheel[i])<0.03f);
    }
    test_command.chassis_mode=CHASSIS_ZERO_FORCE;
    test_tick+=5;ChassisTask();
    /* Feed measured raw speeds that intentionally differ from all targets. */
    for (unsigned i=0;i<4;++i) test_motors[i].measure.speed_aps=(float)(i+1)*600;
    run_command(0,0,3.01559f,90);
    const float measured[]={-100,200,300,-400};
    for (unsigned i=0;i<4;++i) assert(chassis_debug.wheel_actual_rpm[i]==measured[i]);
    test_command.chassis_mode=CHASSIS_ZERO_FORCE;
    test_tick+=5;ChassisTask();
    for (unsigned i=0;i<4;++i) assert(test_motors[i].stop_flag==MOTOR_STOP &&
                                    test_motors[i].motor_controller.pid_ref==0);
    assert(ramp_vx==0 && ramp_vy==0 && ramp_wz==0);
    run_command(0,0,0,0); /* No unconditional S-mode spin. */
    run_command(0.4f,0,3.01559f,180);
    test_fault=1;test_tick+=5;ChassisTask();
    for (unsigned i=0;i<4;++i) assert(test_motors[i].stop_flag==MOTOR_STOP &&
                                    test_motors[i].motor_controller.pid_ref==0);
    assert(ramp_vx==0 && ramp_vy==0 && ramp_wz==0);
    test_fault=0;run_command(0,0,0,0);
    printf("PASS: production ChassisTask: 3240 mixed wheel cases, 12s fixed-world translation with spin, 96 actual remote-spin comparisons, no duplicate transform, real feedback source, stop/fault reset; peak=%.3frpm.\n",test_peak_rpm);
    return 0;
}
