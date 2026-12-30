#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
/* Exercise the real application, PID, raw CAN decoder, motor polarity/slots
 * and final CAN sender together. Only hardware/RC/message transport is stubbed. */
#include "../../application/shoot/shoot.c"
#include "../../modules/motor/DJImotor/dji_motor.c"

CAN_HandleTypeDef hcan1={1},hcan2={2};
static CANInstance test_can[8];
static DaemonInstance test_daemon[8];
static unsigned can_count,daemon_count;
static Publisher_t test_pub;
static Subscriber_t test_sub;
static uint32_t test_tick=100;
static Shoot_Ctrl_Cmd_s test_command;
static RemoteControlSnapshot test_remote={.generation=1,.online=1,.mode=1,.switch_right=RC_SW_MID};
static int16_t sent_left,sent_right,sent_loader,sent_neighbor;
static unsigned send_count;

uint32_t HAL_GetTick(void) { return test_tick; }
float DWT_GetDeltaT(uint32_t *counter) { ++*counter;return 0.001f; }
float DWT_GetTimeline_ms(void) { return (float)test_tick; }
void RemoteControlGetSnapshot(RemoteControlSnapshot *s) { *s=test_remote; }
DaemonInstance *DaemonRegister(Daemon_Init_Config_s *c)
{
    assert(daemon_count<8);
    DaemonInstance *d=&test_daemon[daemon_count++];
    d->reload_count=d->temp_count=c->reload_count;d->owner_id=c->owner_id;return d;
}
uint8_t DaemonIsOnline(DaemonInstance *d) { return d && d->temp_count>0; }
void DaemonReload(DaemonInstance *d) { d->temp_count=d->reload_count; }
CANInstance *CANRegister(CAN_Init_Config_s *c)
{
    assert(can_count<8);
    CANInstance *p=&test_can[can_count++];
    p->can_handle=c->can_handle;p->id=c->id;p->tx_id=c->tx_id;p->rx_id=c->rx_id;
    return p;
}
static int16_t slot_current(const uint8_t *data,unsigned slot)
{ return (int16_t)((uint16_t)data[2*slot]<<8 | data[2*slot+1]); }
void CANTransmit(CANInstance *p,float timeout)
{
    (void)timeout;++send_count;
    if (p->can_handle==&hcan2 && p->txconf.StdId==0x1ff) {
        sent_left=slot_current(p->tx_buff,3); /* M3508 ID8 */
        sent_right=slot_current(p->tx_buff,0); /* M3508 ID5 */
        sent_neighbor=slot_current(p->tx_buff,1); /* unrelated GM6020 ID2 */
    }
    if (p->can_handle==&hcan2 && p->txconf.StdId==0x200)
        sent_loader=slot_current(p->tx_buff,3); /* M2006 ID4 */
}
Publisher_t *PubRegister(char *n,uint8_t size) { (void)n;(void)size;return &test_pub; }
Subscriber_t *SubRegister(char *n,uint8_t size) { (void)n;(void)size;return &test_sub; }
uint8_t PubPushMessage(Publisher_t *p,void *data) { (void)p;(void)data;return 1; }
uint8_t SubGetMessage(Subscriber_t *p,void *data)
{ (void)p;*(Shoot_Ctrl_Cmd_s *)data=test_command;return 1; }

static void feedback(DJIMotorInstance *m,int16_t rpm)
{
    uint8_t *p=m->motor_can_instance->rx_buff;
    memset(p,0,8);p[2]=(uint8_t)((uint16_t)rpm>>8);p[3]=(uint8_t)rpm;
    DecodeDJIMotor(m->motor_can_instance);
    assert(m->measure.raw_speed_rpm==rpm && m->last_feedback_ms==test_tick);
}
static void fresh_pair(int16_t left,int16_t right)
{ feedback(friction_l,left);feedback(friction_r,right); }
static void expect_brake(int16_t left,int16_t right)
{
    DJIMotorControl();
    assert(sent_left==(int16_t)FrictionBrakeCurrent((float)left));
    assert(sent_right==(int16_t)FrictionBrakeCurrent((float)right));
    assert((int32_t)sent_left*left<=0 && (int32_t)sent_right*right<=0);
    assert(abs(sent_left)<=6000 && abs(sent_right)<=6000);
    assert(sent_loader==0 && loader->stop_flag==MOTOR_STOP);
    assert(sent_neighbor==200); /* Other slot on the same 0x1ff is untouched. */
}
static void expect_off(void)
{ DJIMotorControl();assert(sent_left==0 && sent_right==0); }
static void start_running(void)
{
    test_remote=(RemoteControlSnapshot){.generation=test_remote.generation+1,
        .online=1,.mode=1,.switch_right=RC_SW_MID,.custom_left=1};
    test_command=(Shoot_Ctrl_Cmd_s){.shoot_mode=SHOOT_ON,.friction_mode=FRICTION_ON,
        .load_mode=LOAD_STOP,.shoot_rate=15,.bullet_speed=SMALL_AMU_15};
    test_tick+=5;fresh_pair(2000,-2000);ShootTask();DJIMotorControl();
    assert(friction_control.running && sent_left>0 && sent_right<0);
}
static uint32_t release_running(void)
{
    test_remote.custom_left=0;test_command.shoot_mode=SHOOT_OFF;
    test_command.friction_mode=FRICTION_OFF;test_command.load_mode=LOAD_STOP;
    test_tick+=5;fresh_pair(5000,-5000);ShootTask();expect_brake(5000,-5000);
    assert(shoot_friction_debug.brake_mask==3 && !friction_control.running);
    return test_tick;
}

int main(void)
{
    ShootInit();assert(idx==3);
    Motor_Init_Config_s neighbor={.can_init_config={.can_handle=&hcan2,.tx_id=2},
        .motor_type=GM6020,.controller_setting_init_config={.outer_loop_type=SPEED_LOOP,
        .close_loop_type=SPEED_LOOP},.controller_param_init_config={.speed_PID={.Kp=2,.MaxOut=1000}}};
    DJIMotorInstance *other=DJIMotorInit(&neighbor);DJIMotorSetRef(other,100);
    assert(other->output_filter==NULL);
    /* Spinning feedback at boot does not authorize braking. */
    fresh_pair(5000,-5000);ShootTask();expect_off();
    assert(!shoot_friction_debug.brake_mask);

    start_running();
    test_command.load_mode=LOAD_BURSTFIRE;test_tick+=5;fresh_pair(2000,-2000);
    ShootTask();DJIMotorControl();assert(loader->stop_flag==MOTOR_ENALBED && sent_loader>0);
    /* Trigger release alone stops feed; the held wheel button keeps running. */
    test_command.load_mode=LOAD_STOP;test_tick+=5;fresh_pair(2000,-2000);ShootTask();DJIMotorControl();
    assert(friction_control.running && sent_left>0 && sent_right<0 && !shoot_friction_debug.brake_mask);
    /* Input can change after the command task, before the final motor sender. */
    test_remote.custom_left=0;expect_off();
    release_running();
    assert(friction_l->motor_controller.speed_PID.Iout==0 &&
           friction_r->motor_controller.current_PID.Iout==0);
    test_tick+=1;fresh_pair(2000,-1500);expect_brake(2000,-1500);
    assert(sent_left==-4000 && sent_right==3000); /* P=2 below current saturation. */
    /* New RAW direction wins over stale filtered velocity and motor reversal. */
    test_tick+=1;fresh_pair(-5000,5000);expect_brake(-5000,5000);
    test_tick+=1;fresh_pair(-100,5000);DJIMotorControl();
    assert(sent_left==0 && sent_right==-6000 && shoot_friction_debug.brake_mask==2);
    test_tick+=1;fresh_pair(-5000,5000);DJIMotorControl();assert(sent_left==0);
    test_tick+=1;fresh_pair(-5000,120);DJIMotorControl();assert(sent_left==0 && sent_right==0);
    /* No bounce/rearm after an individual wheel has left the brake window. */
    test_tick+=1;fresh_pair(5000,-5000);ShootTask();expect_off();

    start_running();const uint32_t release_tick=release_running();
    for (unsigned i=1;i<140;++i) {
        test_tick=release_tick+i*5;fresh_pair(5000,-5000);ShootTask();expect_brake(5000,-5000);
    }
    test_tick=release_tick+700;fresh_pair(5000,-5000);ShootTask();expect_off();
    test_tick+=5;fresh_pair(5000,-5000);ShootTask();expect_off();

    start_running();const uint32_t command_tick=release_running();
    test_tick=command_tick+9;fresh_pair(5000,-5000);expect_brake(5000,-5000);
    test_tick=command_tick+10;fresh_pair(5000,-5000);expect_off();
    test_tick+=1;ShootTask();expect_off(); /* Do not resume an expired brake. */

    for (unsigned fault=0;fault<9;++fault) {
        start_running();release_running();test_tick+=1;
        if (fault==0) test_remote.pause=1;
        if (fault==1) test_remote.online=0;
        if (fault==2) { test_remote.mode=0;test_remote.switch_right=RC_SW_UP; }
        if (fault==3) { test_remote.mode=2;test_remote.switch_right=RC_SW_DOWN; }
        if (fault==4) ++test_remote.generation; /* Pause/mode changed and returned between tasks. */
        if (fault==5) friction_r->last_feedback_ms=test_tick-20;
        if (fault==6) friction_r->daemon->temp_count=0;
        if (fault==7) friction_l->measure.speed_aps=NAN;
        if (fault==8) friction_l->feed_cnt=0;
        expect_off();assert(!shoot_friction_debug.brake_mask);
        test_remote.pause=0;test_remote.online=1;test_remote.mode=1;test_remote.switch_right=RC_SW_MID;
        if (fault==7) friction_l->measure.speed_aps=0; /* Restore the injected corrupt sample explicitly. */
        test_tick+=1;fresh_pair(5000,-5000);ShootTask();expect_off();
    }
    start_running();release_running();test_remote.custom_left=1;
    expect_off();assert(!shoot_friction_debug.brake_mask);
    test_command.shoot_mode=SHOOT_ON;test_command.friction_mode=FRICTION_ON;
    test_tick+=1;fresh_pair(2000,-2000);ShootTask();DJIMotorControl();assert(sent_left>0 && sent_right<0);
    release_running();DJIMotorStop(friction_l);DJIMotorControl();assert(sent_left==0);

    /* Unsigned timers retain the same 700ms deadline across HAL tick wrap. */
    test_tick=UINT32_MAX-12;start_running();const uint32_t wrap_start=release_running();
    test_tick=wrap_start+5;fresh_pair(5000,-5000);ShootTask();expect_brake(5000,-5000);
    test_tick=wrap_start+700;fresh_pair(5000,-5000);ShootTask();expect_off();
    assert(send_count>100);
    puts("PASS: production ShootTask + raw CAN decode + PID + final CAN frames: native +/-6000 release brake, 120rpm per-wheel exit, 700ms/10ms deadlines, Pause/RC/mode/epoch/feedback veto, no stale restart, feed stop, neighbor slots and tick wrap.");
    return 0;
}
