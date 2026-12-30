#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../../application/cmd/robot_cmd.c"

UART_HandleTypeDef huart1;
volatile UsbNavigationState g_usb_navigation;
static RC_ctrl_t remote[2];
static Publisher_t pubs[3];
static Subscriber_t subscriber;
static Chassis_Ctrl_Cmd_s published_chassis;
static Gimbal_Ctrl_Cmd_s published_gimbal;
static Shoot_Ctrl_Cmd_s published_shoot;
static uint8_t remote_online=1,link_blocked,stop_requested;
uint32_t HAL_GetTick(void) { return 100; }
RC_ctrl_t *RemoteControlInit(UART_HandleTypeDef *h) { (void)h;return remote; }
uint8_t RemoteControlIsOnline(void) { return remote_online; }
Publisher_t *PubRegister(char *name,uint8_t len)
{
    (void)len;
    return !strcmp(name,"chassis_cmd") ? &pubs[0] : !strcmp(name,"gimbal_cmd") ? &pubs[1] : &pubs[2];
}
Subscriber_t *SubRegister(char *name,uint8_t len) { (void)name;(void)len;return &subscriber; }
uint8_t SubGetMessage(Subscriber_t *s,void *p) { (void)s;(void)p;return 0; }
uint8_t PubPushMessage(Publisher_t *p,void *data)
{
    if (p==&pubs[0]) published_chassis=*(Chassis_Ctrl_Cmd_s *)data;
    if (p==&pubs[1]) published_gimbal=*(Gimbal_Ctrl_Cmd_s *)data;
    if (p==&pubs[2]) published_shoot=*(Shoot_Ctrl_Cmd_s *)data;
    return 1;
}
void NavigationAdapterSetRemoteState(uint8_t on,uint8_t nav,uint8_t manual,uint8_t spin,
                                    uint8_t mode,uint8_t pause)
{ (void)on;(void)nav;(void)manual;(void)spin;(void)mode;(void)pause; }
void NavigationAdapterGetCommand(float *vx,float *vy,float *wz,uint8_t *active)
{
    *vx=g_usb_navigation.target_vx_mps;*vy=g_usb_navigation.target_vy_mps;
    *wz=g_usb_navigation.target_wz_radps;*active=g_usb_navigation.target_active;
}
uint8_t USBNavigationLinkBlocked(void) { return link_blocked; }
uint8_t USBNavigationScanHoldRequested(void) { return stop_requested; }
uint8_t GimbalNavigationHoldHealthy(void) { return 1; }
void RefereeSetAttribute(float a,float b,float c,float d,float e,float f,float g)
{ (void)a;(void)b;(void)c;(void)d;(void)e;(void)f;(void)g; }
void VisionSetFlag(Enemy_Color_e a,Work_Mode_e b,Bullet_Speed_e c) { (void)a;(void)b;(void)c; }
void SlamSetAttribute(float a,float b,float c) { (void)a;(void)b;(void)c; }
void VisionSetAttribute(float a,float b,float c,float d) { (void)a;(void)b;(void)c;(void)d; }
int main(void)
{
    RobotCMDInit();startup_gimbal_homed=1;
    remote[0].rc.mode_switch=2;remote[0].rc.switch_right=RC_SW_DOWN;
    g_usb_navigation.target_active=1;g_usb_navigation.target_vx_mps=0.4f;
    RobotCMDTask();assert(published_chassis.vx==0.4f);
    // Same-loop USB watchdog invalidates the target AFTER RobotCMDTask sampled it.
    g_usb_navigation.target_active=0;g_usb_navigation.target_vx_mps=0;
    RobotCMDRefreshNavigationCommand();
    assert(published_chassis.chassis_mode==CHASSIS_ZERO_FORCE && published_chassis.vx==0 &&
           published_chassis.vy==0 && published_chassis.wz==0);
    RobotCMDTask();
    g_usb_navigation.target_active=1;g_usb_navigation.target_vx_mps=0.4f;
    RobotCMDRefreshNavigationCommand();
    assert(published_chassis.chassis_mode==CHASSIS_NAVIGATION && published_chassis.vx==0.4f);
    link_blocked=1;stop_requested=1;RobotCMDRefreshNavigationCommand();
    assert(published_gimbal.scan_link_blocked && published_gimbal.scan_stop_requested);
    g_usb_navigation.session_exit_event=1;
    remote[0].rc.mode_switch=1;remote[0].rc.switch_right=RC_SW_MID;
    remote[0].rc.rocker_l_=660;
    RobotCMDTask();RobotCMDRefreshNavigationCommand();
    assert(published_chassis.chassis_mode==CHASSIS_ZERO_FORCE && published_chassis.vx==0);
    g_usb_navigation.session_exit_event=0;RobotCMDTask();
    assert(published_chassis.chassis_mode==CHASSIS_FOLLOW_GIMBAL_YAW);
    const float full_input=ChassisRemoteFullStickInput(RADIUS_WHEEL);
    assert(fabsf(published_chassis.vx-full_input)<0.1f);
    for (unsigned spin=0;spin<2;++spin) {
        remote[0].rc.dial=spin ? 500 : 0;
        const int16_t stick_samples[][2]={{0,0},{10,-10},{11,0},{-11,11},{0,-11},{660,660},{-660,0}};
        for (unsigned i=0;i<sizeof(stick_samples)/sizeof(stick_samples[0]);++i) {
            remote[0].rc.rocker_l_=stick_samples[i][0];
            remote[0].rc.rocker_l1=stick_samples[i][1];
            RobotCMDTask();
            const float target=hypotf(published_chassis.vx,published_chassis.vy)/CHASSIS_REMOTE_UNITS_PER_MPS;
            const float raw=hypotf(stick_samples[i][0],stick_samples[i][1])/660.0f*
                full_input/CHASSIS_REMOTE_UNITS_PER_MPS;
            const float wanted=i<2 ? 0.0f : fmaxf(0.2f,raw);
            assert(fabsf(target-wanted)<0.00001f);
            assert(published_chassis.chassis_mode==(spin ? CHASSIS_ROTATE : CHASSIS_FOLLOW_GIMBAL_YAW));
        }
    }
    remote[0].rc.custom_button_left=1;remote[0].rc.trigger_button=1;RobotCMDTask();
    assert(published_shoot.shoot_mode==SHOOT_ON && published_shoot.friction_mode==FRICTION_ON &&
           published_shoot.load_mode==LOAD_BURSTFIRE && published_shoot.shoot_rate==15);
    remote[0].rc.trigger_button=0;RobotCMDTask();
    assert(published_shoot.friction_mode==FRICTION_ON && published_shoot.load_mode==LOAD_STOP);
    remote[0].rc.custom_button_left=0;RobotCMDTask();
    assert(published_shoot.shoot_mode==SHOOT_OFF && published_shoot.friction_mode==FRICTION_OFF &&
           published_shoot.load_mode==LOAD_STOP);
    // Offline RC retains the session request for the gimbal's recovery timer,
    // but EmergencyHandler still disables all outputs.
    remote_online=0;g_usb_navigation.match_session=1;
    RobotCMDTask();
    assert(published_gimbal.scan_auto_requested && published_gimbal.gimbal_mode==GIMBAL_ZERO_FORCE);
    assert(published_chassis.chassis_mode==CHASSIS_ZERO_FORCE);
    puts("PASS: production RobotCMD same-cycle USB fault stop refresh, new target publication, live scan hold, physical S exit stop and offline-session emergency disable.");
}
