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
static float big_response_s,small_response_s;
static float big_load_rate;
static float imu_noise_amplitude;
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
    m->motor_controller.speed_PID.Kp=c->controller_param_init_config.speed_PID.Kp;
    m->motor_controller.speed_PID.IntegralLimit=c->controller_param_init_config.speed_PID.IntegralLimit;
    m->motor_controller.speed_PID.MaxOut=c->controller_param_init_config.speed_PID.MaxOut;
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
        if (m==big_yaw) rate+=big_load_rate;
    }
    const float response_s=m==big_yaw ? big_response_s : m==small_yaw ? small_response_s : 0;
    if (response_s>0 && m->stop_flag==MOTOR_ENALBED)
        rate=m->measure.speed_aps+0.005f/(response_s+0.005f)*(rate-m->measure.speed_aps);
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
        small_yaw->measure.total_angle-small_zero_total+
        ((tick/5)%2 ? imu_noise_amplitude : -imu_noise_amplitude);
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
    /* Exercise real PitchTask immediately after reset: the loaded RC profile
     * must apply while still HOMING; navigation keeps its original settings. */
    tick=100;
    pitch_motor->feed_cnt=1;pitch_motor->last_feedback_ms=tick;
    pitch_motor->measure.ecd=2450;
    pitch_motor->measure.total_angle=2450*GIMBAL_ENCODER_DEG_PER_COUNT;
    assert(pitch_motor->motor_controller.speed_PID.Kp==GIMBAL_PITCH_SPEED_KP);
    Gimbal_Ctrl_Cmd_s pitch_test={.gimbal_mode=GIMBAL_GYRO_MODE};
    PitchTask(.005f,&pitch_test);
    assert(pitch_state==PITCH_HOMING && !pitch_homed && pitch_motor->stop_flag==MOTOR_ENALBED);
    assert(pitch_motor->motor_controller.speed_PID.Improve & PID_HoldIntegralOutput);
    assert(pitch_motor->motor_controller.speed_PID.Kp==200 &&
           pitch_motor->motor_controller.speed_PID.Ki==120 &&
           pitch_motor->motor_controller.speed_PID.IntegralLimit==10000);
    assert(pitch_motor->motor_controller.angle_PID.MaxOut==20 &&
           pitch_motor->motor_controller.speed_PID.MaxOut==21000);
    pitch_motor->motor_controller.speed_PID.Iout=-9000;
    pitch_test.scan_auto_requested=1;PitchTask(.005f,&pitch_test);
    assert(!(pitch_motor->motor_controller.speed_PID.Improve & PID_HoldIntegralOutput));
    assert(pitch_motor->motor_controller.speed_PID.Kp==100 &&
           pitch_motor->motor_controller.speed_PID.Ki==15 &&
           pitch_motor->motor_controller.speed_PID.IntegralLimit==2000 &&
           pitch_motor->motor_controller.speed_PID.Iout==-2000);
    pitch_test.scan_auto_requested=0;
    pitch_homed=1;pitch_state=PITCH_ACTIVE;pitch_manual_moving=1;pitch_input_idle_s=.03f;
    pitch_motor->measure.ecd=1709;
    pitch_motor->measure.total_angle=1709*GIMBAL_ENCODER_DEG_PER_COUNT;
    pitch_motor->motor_controller.speed_PID.Iout=-22000;
    PitchTask(.005f,&pitch_test);
    assert(pitch_motor->motor_controller.speed_PID.Kp==300 &&
           pitch_motor->motor_controller.speed_PID.Ki==180 &&
           pitch_motor->motor_controller.speed_PID.IntegralLimit==21000 &&
           pitch_motor->motor_controller.speed_PID.Iout==-21000 &&
           pitch_motor->motor_controller.angle_PID.Kp==10);
    assert(fabsf(pitch_target_deg-(2145-1740)*360.0f/8192)<.001f);
    /* Reversal trims only I opposing the new joint direction. A held upward
     * stick at the endpoint may still need positive braking I. */
    pitch_motor->measure.ecd=PITCH_HORIZON_ECD;
    pitch_motor->measure.total_angle=PITCH_HORIZON_ECD*GIMBAL_ENCODER_DEG_PER_COUNT;
    pitch_manual_direction=-1;
    pitch_motor->motor_controller.speed_PID.Iout=16000;
    pitch_test.pitch+=.15f;PitchTask(.005f,&pitch_test);
    assert(pitch_manual_direction==1 && pitch_motor->motor_controller.speed_PID.Iout==2000);
    pitch_motor->motor_controller.speed_PID.Iout=9000;
    pitch_test.pitch+=.15f;PitchTask(.005f,&pitch_test);
    assert(pitch_motor->motor_controller.speed_PID.Iout==9000);
    pitch_manual_direction=-1;
    pitch_motor->motor_controller.speed_PID.Iout=-9000;
    pitch_test.pitch+=.15f;PitchTask(.005f,&pitch_test);
    assert(pitch_motor->motor_controller.speed_PID.Iout==-9000);
    pitch_manual_direction=1;
    pitch_test.pitch-=.15f;PitchTask(.005f,&pitch_test);
    assert(pitch_manual_direction==-1 && pitch_motor->motor_controller.speed_PID.Iout==-2000);
    pitch_test.scan_auto_requested=1;
    pitch_test.pitch+=.15f;PitchTask(.005f,&pitch_test);
    assert(pitch_manual_direction==0 && pitch_motor->motor_controller.speed_PID.Iout==-2000);
    pitch_test.scan_auto_requested=0;
    /* A soft endpoint already requested within 2 degrees is completed after
     * release. Mid-travel release and navigation still capture current angle. */
    const float pitch_lower=(2145-2455)*360.0f/8192;
    pitch_motor->measure.ecd=2455;
    pitch_target_deg=pitch_lower;
    pitch_manual_moving=1;pitch_input_idle_s=.03f;
    PitchTask(.005f,&pitch_test);
    assert(pitch_target_deg==pitch_lower);
    pitch_target_deg=pitch_lower+.1f;
    pitch_manual_moving=1;pitch_input_idle_s=.03f;
    PitchTask(.005f,&pitch_test);
    assert(pitch_target_deg==pitch_lower);
    pitch_manual_direction=-1;pitch_motor->motor_controller.speed_PID.Iout=16000;
    pitch_test.pitch+=.01f;PitchTask(.005f,&pitch_test);
    assert(pitch_manual_direction==-1 && pitch_motor->motor_controller.speed_PID.Iout==16000);
    pitch_manual_moving=1;pitch_input_idle_s=.03f;
    PitchTask(.005f,&pitch_test);
    assert(pitch_target_deg==pitch_lower);
    pitch_target_deg=pitch_lower+.6f;
    pitch_manual_moving=1;pitch_input_idle_s=.03f;
    PitchTask(.005f,&pitch_test);
    assert(pitch_target_deg==pitch_position_deg);
    pitch_motor->measure.ecd=1709;
    pitch_target_deg=(2145-1709)*360.0f/8192;
    pitch_manual_moving=1;pitch_input_idle_s=.03f;
    PitchTask(.005f,&pitch_test);
    assert(fabsf(pitch_target_deg-(2145-1740)*360.0f/8192)<.001f);
    pitch_motor->measure.ecd=PITCH_HORIZON_ECD;
    pitch_target_deg=pitch_lower;
    pitch_manual_moving=1;pitch_input_idle_s=.03f;
    PitchTask(.005f,&pitch_test);
    assert(pitch_target_deg==0);
    pitch_test.scan_auto_requested=1;
    pitch_motor->measure.ecd=2460;
    pitch_target_deg=pitch_lower;
    pitch_manual_moving=1;pitch_input_idle_s=.03f;
    PitchTask(.005f,&pitch_test);
    assert(pitch_target_deg==pitch_position_deg && pitch_target_deg!=pitch_lower);
    /* Independent navigation endpoints remain 1743/2480, while RC uses
     * user-selected 1740/2455. Exercise command clamping, not just macros. */
    pitch_target_deg=pitch_lower;pitch_manual_moving=0;
    for (unsigned i=0;i<12;++i) { pitch_test.pitch-=.15f;PitchTask(.005f,&pitch_test); }
    assert(fabsf(pitch_target_deg-(2145-2480)*360.0f/8192)<.001f);
    pitch_motor->measure.ecd=1745;
    pitch_target_deg=(2145-1743)*360.0f/8192;
    pitch_test.pitch+=.15f;PitchTask(.005f,&pitch_test);
    assert(fabsf(pitch_target_deg-(2145-1743)*360.0f/8192)<.001f);
    pitch_test.scan_auto_requested=0;
    pitch_test.pitch+=.15f;PitchTask(.005f,&pitch_test);
    assert(fabsf(pitch_target_deg-(2145-1740)*360.0f/8192)<.001f);
    pitch_test.gimbal_mode=GIMBAL_ZERO_FORCE;PitchTask(.005f,&pitch_test);
    assert(pitch_motor->stop_flag==MOTOR_STOP && pitch_motor->motor_controller.speed_PID.Ki==0 &&
           pitch_motor->motor_controller.speed_PID.Iout==0 && pitch_lift_feedforward==0);
    assert(!(pitch_motor->motor_controller.speed_PID.Improve & PID_HoldIntegralOutput));
    assert(big_yaw->motor_controller.angle_PID.MaxOut==GIMBAL_BIG_YAW_HOME_MAX_SPEED_DPS);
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
    /* Remote only: ramp actual base motion to the 9000rpm wheel spin and check ground
     * hold plus +/-manual pointing. No navigation-rate command is involved. */
    command.scan_auto_requested=0;command.stabilize_camera_yaw=1;
    command.scan_manual_rate_dps=0; /* Real RobotCMD clears scan-only input in remote mode. */
    for (unsigned i=0;i<10;++i) advance(0);
    const float remote_anchor=camera_yaw_hold.heading_target_deg;
    const uint32_t remote_acquisitions=remote_yaw_continuity.diagnostic.reference_acquisitions;
    const float before_spike=big_yaw->measure.total_angle;
    big_yaw->motor_controller.speed_PID.Iout=-2000;
    big_yaw->measure.total_angle-=24;fresh();
    assert(camera_yaw_hold.tracking && camera_yaw_hold.heading_target_deg==remote_anchor);
    assert(remote_yaw_continuity.diagnostic.sample_rejected &&
           big_yaw->motor_controller.speed_PID.Ki==0 &&
           big_yaw->motor_controller.speed_PID.Iout==-2000 && big_yaw->stop_flag==MOTOR_ENALBED);
    big_yaw->measure.total_angle=before_spike;fresh();
    for (unsigned i=0;i<8;++i) advance(0);
    assert(camera_yaw_hold.heading_target_deg==remote_anchor &&
           remote_yaw_continuity.diagnostic.reference_acquisitions==remote_acquisitions);
    imu_valid=0;fresh();
    assert(remote_yaw_continuity.diagnostic.fault_latched &&
           remote_yaw_continuity.diagnostic.last_reason==REMOTE_YAW_IMU_INVALID);
    assert(big_yaw->stop_flag==MOTOR_STOP && small_yaw->stop_flag==MOTOR_STOP &&
           big_yaw->motor_controller.speed_PID.Iout==0);
    imu_valid=1;fresh();
    assert(big_yaw->stop_flag==MOTOR_STOP && remote_yaw_continuity.diagnostic.fault_latched);
    command.stabilize_camera_yaw=0;fresh();
    assert(!remote_yaw_continuity.diagnostic.fault_latched);
    command.stabilize_camera_yaw=1;fresh();
    assert(big_yaw->stop_flag==MOTOR_ENALBED && camera_yaw_hold.tracking);
    tick+=25;fresh();
    assert(remote_yaw_continuity.diagnostic.fault_latched &&
           remote_yaw_continuity.diagnostic.last_reason==REMOTE_YAW_BAD_DT &&
           big_yaw->stop_flag==MOTOR_STOP && small_yaw->stop_flag==MOTOR_STOP);
    command.stabilize_camera_yaw=0;fresh();
    command.stabilize_camera_yaw=1;fresh();
    for (int sign=-1;sign<=1;sign+=2) {
        for (unsigned i=0;i<800;++i) advance(0);
        for (unsigned i=0;i<1100;++i)
            advance((float)sign*fminf(751.5058f,(float)(i+1)*0.005f*171.48f));
        for (unsigned pointing=0;pointing<3;++pointing) {
            const float world_rate=pointing==0 ? 0 : pointing==1 ? 90.0f : -90.0f;
            float start=0;
            for (unsigned i=0;i<1600;++i) {
                command.yaw+=world_rate*0.005f;
                advance((float)sign*751.5058f);
                assert(camera_yaw_hold.tracking && big_yaw->stop_flag==MOTOR_ENALBED);
                assert(BigYawRunSpeedLimit()==GIMBAL_REMOTE_BIG_YAW_MAX_SPEED_DPS);
                assert(remote_ground_feedback.valid && fabsf(remote_ground_feedback.correction_dps)<=35);
                assert(big_yaw->motor_controller.angle_PID.Kp==GIMBAL_REMOTE_BIG_YAW_ANGLE_KP);
                assert(small_yaw->motor_controller.angle_PID.Kp==GIMBAL_REMOTE_SMALL_YAW_ANGLE_KP);
                assert(fabsf(big_yaw->measure.speed_aps)<=GIMBAL_REMOTE_BIG_YAW_MAX_SPEED_DPS+0.01f);
                assert(small_position>soft_min && small_position<soft_max);
                if (i==999) start=imu.YawTotalAngle;
            }
            assert(fabsf((imu.YawTotalAngle-start)/3-world_rate)<1.0f);
            if (pointing==0) {
                assert(fabsf(camera_yaw_hold.heading_error_deg)<1.0f);
                assert(fabsf(camera_yaw_hold.speed_feedforward_dps)>740);
            }
        }
    }
    /* Non-ideal motor response: compare peak ground error and small-axis travel
     * across RC full-spin acceleration, hold, rapid stop and reversal. */
    for (unsigned i=0;i<1600;++i) advance(0);
    big_response_s=0.050f;small_response_s=0.015f;
    float lag_peak_error=0,lag_peak_joint=0,lag_abs_error=0,base_rate=0;
    const float phases[]={751.5058f,0,-751.5058f,0};
    unsigned lag_samples=0;
    for (unsigned phase=0;phase<4;++phase) for (unsigned i=0;i<1800;++i) {
        const float slew=fabsf(phases[phase])>fabsf(base_rate) ? 171.48f : 617.06f;
        base_rate+=YawClamp(phases[phase]-base_rate,-slew*0.005f,slew*0.005f);
        advance(base_rate);
        assert(camera_yaw_hold.tracking && big_yaw->stop_flag==MOTOR_ENALBED);
        assert(small_position>soft_min && small_position<soft_max);
        assert(fabsf(big_yaw->measure.speed_aps)<=1000.01f);
        lag_peak_error=fmaxf(lag_peak_error,fabsf(camera_yaw_hold.heading_error_deg));
        lag_peak_joint=fmaxf(lag_peak_joint,fabsf(small_position));
        lag_abs_error+=fabsf(camera_yaw_hold.heading_error_deg);++lag_samples;
    }
    printf("RC_LAG_METRICS peak_error=%.6f peak_joint=%.6f mean_error=%.6f\n",
        lag_peak_error,lag_peak_joint,lag_abs_error/lag_samples);
    /* The identical pre-change lag model gave 3.540039 / 6.459961 / 0.480816. */
    assert(lag_peak_error<0.85f && lag_peak_joint<4.5f && lag_abs_error/lag_samples<0.11f);
    /* Steady full spin with load pulses on big yaw; feedback reports actual
     * movement so the shared ground-hold and residual paths must reject it. */
    float disturbance_peak=0,disturbance_sum=0;
    for (unsigned direction=0;direction<2;++direction) {
        const float target=direction ? -751.5058f : 751.5058f;
        for (unsigned i=0;i<1800;++i) {
            base_rate+=YawClamp(target-base_rate,-171.48f*0.005f,171.48f*0.005f);
            advance(base_rate);
        }
        for (unsigned i=0;i<2400;++i) {
            const unsigned pulse=i%160;
            big_load_rate=pulse<20 ? 80 : pulse>=80 && pulse<100 ? -80 : 0;
            advance(base_rate);
            assert(camera_yaw_hold.tracking && small_position>soft_min && small_position<soft_max);
            disturbance_peak=fmaxf(disturbance_peak,fabsf(camera_yaw_hold.heading_error_deg));
            disturbance_sum+=fabsf(camera_yaw_hold.heading_error_deg);
        }
        big_load_rate=0;
        for (unsigned i=0;i<1600;++i) {
            base_rate+=YawClamp(-base_rate,-617.06f*0.005f,617.06f*0.005f);advance(base_rate);
        }
    }
    printf("RC_DISTURBANCE peak_error=%.6f mean_error=%.6f\n",disturbance_peak,disturbance_sum/4800);
    /* Prior version: 1.311523 peak, 0.585784 mean under these identical pulses. */
    assert(disturbance_peak<1.2f && disturbance_sum/4800<0.53f);
    imu_noise_amplitude=0.025f;
    for (unsigned i=0;i<3000;++i) {
        base_rate+=YawClamp(751.5058f-base_rate,-171.48f*0.005f,171.48f*0.005f);
        advance(base_rate);
        assert(camera_yaw_hold.tracking && remote_ground_feedback.valid);
        assert(fabsf(remote_ground_feedback.correction_dps)<=35);
        assert(small_position>soft_min && small_position<soft_max);
        if (i>1500) assert(fabsf(camera_yaw_hold.heading_error_deg)<0.3f);
    }
    imu_noise_amplitude=0;
    for (unsigned i=0;i<1600;++i) {
        base_rate+=YawClamp(-base_rate,-617.06f*0.005f,617.06f*0.005f);advance(base_rate);
    }
    big_response_s=small_response_s=0;
    for (unsigned i=0;i<800;++i) advance(0);
    command.stabilize_camera_yaw=0;command.scan_auto_requested=1;
    fresh();
    assert(BigYawRunSpeedLimit()==GIMBAL_BIG_YAW_MAX_SPEED_DPS);
    assert(!remote_ground_feedback.valid && remote_ground_feedback.correction_dps==0);
    assert(big_yaw->motor_controller.angle_PID.Kp==GIMBAL_BIG_YAW_ANGLE_KP);
    assert(small_yaw->motor_controller.angle_PID.Kp==GIMBAL_SMALL_YAW_ANGLE_KP);
    assert(fabsf(big_yaw->motor_controller.angle_PID.MaxOut+fabsf(big_spin_speed_ff)-500)<0.001f);
    puts("PASS: RC-only 1000dps yaw budget tracks +/-751.506dps base plus +/-90dps manual aim in ideal GimbalTask; navigation remains 500dps with unchanged joint bounds.");
    // A fresh lock is a local adapter input, never synthesized from USB HB.
    GimbalSubmitAimTarget(20,1,1); fresh();
    assert(scan_state.scan_mode==GIMBAL_SCAN_TRACK);
    imu_valid=0; fresh();
    assert(scan_state.scan_mode==GIMBAL_SCAN_FAULT);
    assert(big_yaw->stop_flag==MOTOR_STOP && small_yaw->stop_flag==MOTOR_STOP);
    assert(!remote_ground_feedback.valid && remote_ground_feedback.correction_dps==0);
    assert(big_yaw->motor_controller.angle_PID.Kp==GIMBAL_BIG_YAW_ANGLE_KP);
    assert(small_yaw->motor_controller.angle_PID.Kp==GIMBAL_SMALL_YAW_ANGLE_KP);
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
