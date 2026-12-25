#include <assert.h>
#include <stdio.h>
#include "../../application/gimbal/gimbal.c"

CAN_HandleTypeDef hcan1={1}, hcan2={2};
static DJIMotorInstance motors[3];
static DaemonInstance daemons[3];
static unsigned motor_count;
static uint32_t tick;
static uint8_t imu_valid=1;
static attitude_t imu;
static Gimbal_Ctrl_Cmd_s command;
static float chassis_heading;
static Publisher_t pub;
static Subscriber_t sub;
uint32_t HAL_GetTick(void) { return tick; }
attitude_t *INS_Init(void) { return &imu; }
uint8_t INS_ReadYaw(float *yaw, uint32_t age) { (void)age; *yaw=imu.YawTotalAngle; return imu_valid; }
uint8_t DaemonIsOnline(DaemonInstance *d) { return d->temp_count!=0; }
DJIMotorInstance *DJIMotorInit(Motor_Init_Config_s *c)
{
    assert(motor_count<3);
    DJIMotorInstance *m=&motors[motor_count];
    m->motor_settings=c->controller_setting_init_config;
    m->motor_controller.angle_PID.Kp=c->controller_param_init_config.angle_PID.Kp;
    m->motor_controller.angle_PID.MaxOut=c->controller_param_init_config.angle_PID.MaxOut;
    m->motor_controller.speed_feedforward_ptr=c->controller_param_init_config.speed_feedforward_ptr;
    m->daemon=&daemons[motor_count++];
    m->daemon->temp_count=1;
    return m;
}
void DJIMotorSetRef(DJIMotorInstance *m,float r) { m->motor_controller.pid_ref=r; }
void DJIMotorStop(DJIMotorInstance *m) { m->stop_flag=MOTOR_STOP; }
void DJIMotorEnable(DJIMotorInstance *m) { m->stop_flag=MOTOR_ENALBED; }
void DJIMotorOuterLoop(DJIMotorInstance *m,Closeloop_Type_e l) { m->motor_settings.outer_loop_type=l; }
Publisher_t *PubRegister(char *n,uint8_t len) { (void)n;(void)len;return &pub; }
Subscriber_t *SubRegister(char *n,uint8_t len) { (void)n;(void)len;return &sub; }
uint8_t SubGetMessage(Subscriber_t *s,void *data) { (void)s; *(Gimbal_Ctrl_Cmd_s *)data=command;return 1; }
uint8_t PubPushMessage(Publisher_t *p,void *data) { (void)p;(void)data;return 1; }
static void fresh(void)
{
    tick+=5;
    for (unsigned i=0;i<3;++i) { motors[i].last_feedback_ms=tick; motors[i].feed_cnt=1; }
    GimbalTask();
}
static void advance_motor(DJIMotorInstance *m)
{
    float rate=0.0f;
    if (m->stop_flag==MOTOR_ENALBED) {
        assert(m->motor_settings.outer_loop_type==ANGLE_LOOP);
        rate=YawClamp(m->motor_controller.angle_PID.Kp *
            (m->motor_controller.pid_ref-m->measure.total_angle),
            -m->motor_controller.angle_PID.MaxOut,m->motor_controller.angle_PID.MaxOut);
        if (m->motor_controller.speed_feedforward_ptr) rate+=*m->motor_controller.speed_feedforward_ptr;
    }
    m->measure.speed_aps=rate;
    m->measure.total_angle+=rate*0.005f;
    float angle=fmodf(m->measure.total_angle,360.0f);
    if (angle<0) angle+=360;
    m->measure.ecd=(uint16_t)(angle/GIMBAL_ENCODER_DEG_PER_COUNT);
}
static void advance(float chassis_rate)
{
    // Synthetic ideal rate response; test the shared angle/feedforward commands,
    // not real-motor PI settling or mechanical feasibility.
    advance_motor(big_yaw);
    advance_motor(small_yaw);
    chassis_heading+=chassis_rate*0.005f;
    imu.YawTotalAngle=chassis_heading+big_yaw->measure.total_angle+
        small_yaw->measure.total_angle-small_zero_total;
    fresh();
}
static void recover_in_s(void)
{
    const uint32_t start=tick;
    assert(command.scan_auto_requested);
    for (unsigned i=0;i<199;++i) {
        fresh();
        assert(big_yaw->stop_flag==MOTOR_STOP);
    }
    for (unsigned i=0;i<10 && big_yaw->stop_flag==MOTOR_STOP;++i) fresh();
    assert(big_yaw->stop_flag==MOTOR_ENALBED && tick-start>=1000);
    assert(scan_state.requested_yaw_rate_degps<=GIMBAL_SCAN_ACCEL_DPS2*0.02f);
    assert(big_yaw->motor_controller.speed_PID.Iout==0);
}
int main(void)
{
    GimbalInit();
    tick=100;
    yaw_state=YAW_ACTIVE; pitch_state=PITCH_ACTIVE;
    yaw_homed=pitch_homed=1;
    big_yaw->measure.ecd=YAW_CHASSIS_ALIGN_ECD;
    big_yaw->measure.total_angle=YAW_CHASSIS_ALIGN_ECD*GIMBAL_ENCODER_DEG_PER_COUNT;
    small_yaw->measure.ecd=SMALL_YAW_ZERO_ECD;
    small_zero_total=small_yaw->measure.total_angle=SMALL_YAW_ZERO_ECD*GIMBAL_ENCODER_DEG_PER_COUNT;
    pitch_motor->measure.ecd=PITCH_HORIZON_ECD;
    pitch_horizon_total_deg=pitch_motor->measure.total_angle=PITCH_HORIZON_ECD*GIMBAL_ENCODER_DEG_PER_COUNT;
    command=(Gimbal_Ctrl_Cmd_s){.gimbal_mode=GIMBAL_GYRO_MODE,.scan_auto_requested=1};
    imu.YawTotalAngle=big_yaw->measure.total_angle;
    // Same and opposite base spin, stopping and reversing. No chassis command
    // is passed to GimbalTask; compensate measured IMU/encoder motion only.
    const float chassis_rates[]={0,172.7806f,-172.7806f,80,-100,0};
    for (unsigned scenario=0;scenario<sizeof(chassis_rates)/sizeof(chassis_rates[0]);++scenario) {
        float start_big=0,start_camera=0;
        for (unsigned i=0;i<4000;++i) {
            advance(chassis_rates[scenario]);
            assert(big_yaw->stop_flag==MOTOR_ENALBED);
            assert(scan_state.scan_mode==GIMBAL_SCAN_SEARCH);
            assert(camera_yaw_hold.tracking);
            assert(fabsf(big_yaw->measure.speed_aps)<=GIMBAL_BIG_YAW_MAX_SPEED_DPS+0.001f);
            if (i==2999) {
                start_big=chassis_heading+big_yaw->measure.total_angle;
                start_camera=imu.YawTotalAngle;
            }
        }
        assert(fabsf((chassis_heading+big_yaw->measure.total_angle-start_big)/5.0f-120)<1.0f);
        assert(fabsf((imu.YawTotalAngle-start_camera)/5.0f-120)<1.0f);
        const float needed_relative_rate=120.0f-chassis_rates[scenario];
        const float ff_budget=GIMBAL_BIG_YAW_MAX_SPEED_DPS-CAMERA_YAW_CORRECTION_RESERVE_DPS;
        if (needed_relative_rate>ff_budget) {
            /* At maximum opposite chassis spin, the existing angle loop supplies
             * the part beyond the feedforward budget. A finite joint offset is
             * expected; ground rate, heading and real travel limits still hold. */
            const float expected_offset=(needed_relative_rate-ff_budget)/GIMBAL_BIG_YAW_ANGLE_KP;
            assert(fabsf(small_position-expected_offset)<0.5f);
            assert(fabsf(camera_yaw_hold.heading_error_deg)<1.0f);
            assert(small_position>soft_min && small_position<soft_max);
        } else assert(fabsf(small_position)<3.0f);
    }
    assert(big_yaw->measure.total_angle>720);
    assert(big_reference_epoch==1 && !big_angle_fault);
    assert(fabsf(scan_state.requested_yaw_rate_degps-120)<0.001f);
    assert(big_yaw->motor_settings.outer_loop_type==ANGLE_LOOP);
    command.scan_manual_override=1; command.scan_manual_rate_dps=-15;
    const float old=scan_state.requested_yaw_rate_degps;
    advance(0);
    assert(scan_state.scan_mode==GIMBAL_SCAN_MANUAL);
    assert(fabsf(scan_state.requested_yaw_rate_degps-old)<=0.451f);
    // HOLD also uses the same remote ground-heading stabilization at zero input.
    command.scan_manual_override=0; command.scan_stop_requested=1;
    for (unsigned i=0;i<1000;++i) advance(100);
    assert(scan_state.scan_mode==GIMBAL_SCAN_HOLD && camera_yaw_hold.tracking);
    const float hold_heading=camera_yaw_hold.heading_target_deg;
    for (unsigned i=0;i<1000;++i) advance(-100);
    assert(fabsf(camera_yaw_hold.heading_target_deg-hold_heading)<0.001f);
    assert(fabsf(imu.YawTotalAngle-hold_heading)<2.0f);
    command.scan_stop_requested=0;
    // TRACK produces ground-rate input too; chassis compensation must happen
    // once in the shared controller, not again in the target arbiter.
    const float aim_heading=imu.YawTotalAngle;
    for (unsigned scenario=0;scenario<2;++scenario) {
        for (unsigned i=0;i<2000;++i) {
            GimbalSubmitAimTarget(aim_heading,0,1);
            advance(scenario ? -120.0f : 120.0f);
            assert(scan_state.scan_mode==GIMBAL_SCAN_TRACK);
        }
        assert(fabsf(imu.YawTotalAngle-aim_heading)<2.0f);
    }
    // A fresh lock is a local adapter input, never synthesized from USB HB.
    GimbalSubmitAimTarget(20,1,1); fresh();
    assert(scan_state.scan_mode==GIMBAL_SCAN_TRACK);
    imu_valid=0; fresh();
    assert(scan_state.scan_mode==GIMBAL_SCAN_FAULT);
    assert(big_yaw->stop_flag==MOTOR_STOP && small_yaw->stop_flag==MOTOR_STOP);
    assert(big_yaw->motor_controller.speed_PID.Ki==0);
    imu_valid=1; recover_in_s();
    GimbalSubmitAimTarget(0,0,0);
    command.scan_auto_requested=1; fresh();
    assert(big_yaw->stop_flag==MOTOR_ENALBED);
    // SEARCH now requires IMU too: cannot revert to base-relative speed on loss.
    imu_valid=0; fresh();
    assert(scan_state.scan_mode==GIMBAL_SCAN_FAULT && big_yaw->stop_flag==MOTOR_STOP);
    imu_valid=1; recover_in_s();
    imu.YawTotalAngle+=20.0f;
    fresh();
    assert(scan_state.scan_mode==GIMBAL_SCAN_FAULT && big_yaw->stop_flag==MOTOR_STOP);
    assert(!camera_yaw_hold.tracking);
    recover_in_s();
    // Missing pitch feedback must stop yaw too, without a later Enable override.
    tick+=40; big_yaw->last_feedback_ms=small_yaw->last_feedback_ms=tick;
    GimbalTask();
    assert(big_yaw->stop_flag==MOTOR_STOP && small_yaw->stop_flag==MOTOR_STOP);
    recover_in_s();
    command.scan_link_blocked=1; fresh();
    assert(big_yaw->stop_flag==MOTOR_STOP);
    command.scan_link_blocked=0; recover_in_s();
    command.scan_paused=1; command.gimbal_mode=GIMBAL_ZERO_FORCE; fresh();
    assert(big_yaw->stop_flag==MOTOR_STOP && small_yaw->stop_flag==MOTOR_STOP && pitch_motor->stop_flag==MOTOR_STOP);
    // An implausible encoder reset changes the reference epoch, never a normal wrap.
    command.scan_paused=0; command.gimbal_mode=GIMBAL_GYRO_MODE;
    recover_in_s();
    big_yaw->measure.ecd=(big_yaw->measure.ecd+2048u)%8192u;
    fresh();
    assert(big_angle_fault && big_reference_epoch==2);
    GimbalNavigationHoldHealthy();
    assert(!nav_diag.big_yaw_angle_valid && nav_diag.reference_epoch==2);
    for (unsigned i=0;i<500;++i) { fresh();assert(big_angle_fault); }
    assert(big_yaw->stop_flag==MOTOR_STOP && command.scan_auto_requested);
    GimbalNavigationHoldHealthy();assert(!nav_diag.big_yaw_angle_valid);
    // Hard range faults are NOT repaired by waiting or by USB handshakes.
    pitch_state=PITCH_HARD_RANGE_FAULT;fresh();
    for (unsigned i=0;i<500;++i) fresh();
    assert(big_yaw->stop_flag==MOTOR_STOP && pitch_state==PITCH_HARD_RANGE_FAULT);
    // Separate cold-boot fixture: initial missing feedback must not create a
    // cycle of "must finish homing before allowed to recover before homing".
    big_angle_fault=0;big_sample_seen=0;scan_state=(GimbalScanState){0};
    yaw_state=YAW_WAIT;pitch_state=PITCH_WAIT_FEEDBACK;yaw_homed=pitch_homed=0;
    small_yaw->measure.ecd=SMALL_YAW_ZERO_ECD+114;
    small_yaw->measure.total_angle=small_yaw->measure.ecd*GIMBAL_ENCODER_DEG_PER_COUNT;
    big_yaw->feed_cnt=small_yaw->feed_cnt=pitch_motor->feed_cnt=0;
    GimbalTask();assert(big_yaw->stop_flag==MOTOR_STOP);
    for (unsigned i=0;i<1200;++i) advance(0);
    assert(yaw_state==YAW_ACTIVE && pitch_state==PITCH_ACTIVE &&
           scan_state.scan_mode==GIMBAL_SCAN_SEARCH && big_yaw->stop_flag==MOTOR_ENALBED);
    puts("PASS: production ground-rate stabilization +/-172.8dps base motion; S-held IMU stale/jump, pitch/CAN, USB and Pause recovery >=1000ms, zero-based restart/PID reset; uncalibrated reference and permanent hard faults remain invalid/stopped.");
}
