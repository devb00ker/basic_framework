#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "gimbal.h"
#include "chassis.h"
/* Compile the real parser, CRC, scheduler, buffers and interlocks. Exposing
 * static helpers here only supplies valid input frames without hardware. */
#include "../../application/navigation/usb_navigation.c"

static uint32_t tick;
static USBD_CDC_HandleTypeDef cdc;
USBD_HandleTypeDef hUsbDeviceFS={USBD_STATE_CONFIGURED,&cdc};
volatile Chassis_Debug_s chassis_debug;
static GimbalNavigationDiagnostics diag;
static USBCallback complete, receive;
static uint8_t rx_data[64], saved_tx[64];
static uint8_t *in_flight;
static uint16_t in_flight_length;
static unsigned counts[5];
static uint8_t force_busy;
static float nav_vx = 0.1f, nav_vy, nav_wz;
static uint8_t test_requested=1u, test_rc_online=1u, test_pause;
uint32_t HAL_GetTick(void) { return tick; }
uint8_t GimbalNavigationHoldHealthy(void) { return 0; }
const volatile GimbalNavigationDiagnostics *GimbalNavigationGetDiagnostics(void) { return &diag; }
void GimbalGetScanState(GimbalScanState *s)
{
    *s=(GimbalScanState){.sample_time_ms=tick-5,.scan_mode=1,.state_bits=3,
        .requested_yaw_rate_degps=15};
}
uint8_t *CDCInitRxbufferNcallback(USBCallback tx, USBCallback rx)
{ complete=tx; receive=rx; return rx_data; }
uint8_t CDC_Transmit_FS(uint8_t *data, uint16_t length)
{
    if (force_busy) return 1;
    assert(!cdc.TxState && length <= sizeof(saved_tx));
    memcpy(saved_tx,data,length); in_flight=data; in_flight_length=length;
    cdc.TxState=1;
    assert(Crc8(data,3)==data[3]);
    assert(Crc16Modbus(data,length-2)==ReadU16(data+length-2));
    const uint16_t id=ReadU16(data+4);
    assert(id==0x8001 || id==0x8003 || id==0x8004 || id==0x8006 || id==0x8101);
    if (id==0x8001) { assert(length==36); ++counts[0]; }
    if (id==0x8003) {
        const uint8_t valid=diag.big_yaw_online && diag.big_yaw_angle_valid;
        assert(length==40 && ReadU16(data+8+10)==(valid ? diag.big_yaw_ecd : 0));
        assert(ReadU32(data+8+6)==(valid ? diag.big_yaw_sample_time_ms : 0));
        ++counts[1];
    }
    if (id==0x8004) {
        assert(length==32 && ReadU16(data+6)==0 && ReadU16(data+1)==24);
        assert(data[18]==1 && data[19]==0 && ReadU16(data+20)==3);
        assert(ReadFloat32(data+22)==15 && ReadU32(data+14)==tick-5);
        ++counts[2];
    }
    if (id==0x8101) ++counts[3];
    if (id==0x8006) {
        assert(length==30 && ReadU16(data+1)==22 && ReadU16(data+6)==0);
        assert(data[18]==1 && data[19]==recovery.rc_online && data[20]==recovery.nav_switch);
        assert(data[21]==recovery.pause_active && data[22]==recovery.match_session &&
               data[23]==recovery.recovery_state);
        assert(ReadU32(data+14)==tick && ReadU32(data+24)==recovery.fault_mask);
        ++counts[4];
    }
    return USBD_OK;
}
static void finish(void)
{
    if (!cdc.TxState) return;
    assert(memcmp(in_flight,saved_tx,in_flight_length)==0);
    cdc.TxState=0; complete(in_flight_length);
}
static void heartbeat(void)
{
    uint8_t p[10]={0}; p[6]=test_requested;
    receive(BuildFrame(MSG_HEARTBEAT,1,p,sizeof(p),rx_data));
}
static void nav(void)
{
    uint8_t p[22]={0};
    WriteFloat32(p+6,nav_vx); WriteFloat32(p+10,nav_vy); WriteFloat32(p+14,nav_wz);
    p[18]=1; WriteU16(p+20,100);
    receive(BuildFrame(MSG_NAV_CMD,3,p,sizeof(p),rx_data));
}
static void pass(uint8_t mode, int send_hb, int send_nav)
{
    tick+=5; finish();
    NavigationAdapterSetRemoteState(test_rc_online,mode==2 && !test_pause,mode==1,0,mode,test_pause);
    chassis_debug.tick_ms=tick;
    diag.big_yaw_sample_time_ms=tick-2;
    if (send_hb) heartbeat();
    if (send_nav) nav();
    USBNavigation_Task();
}
static void qualify_and_handshake(void)
{
    nav_vx=nav_vy=nav_wz=0;test_requested=0;
    for (unsigned i=0;i<220;++i) { pass(2,i%10==0,i%4==0);assert(!g_usb_navigation.target_active); }
    assert(recovery.recovery_state==NAV_RECOVERY_NEW_COMMAND && recovery.stable_confirmed);
    pass(2,1,1); // New disabled heartbeat, zero frames while disabled do not execute.
    test_requested=1;pass(2,1,1);
    assert(!g_usb_navigation.target_active && recovery.zero_seen);
    nav_vx=0.1f;pass(2,0,1);
    assert(g_usb_navigation.target_active && fabsf(g_usb_navigation.target_vx_mps-0.2f)<1e-6f);
}
static void expect_zero(void)
{
    assert(!g_usb_navigation.target_active && g_usb_navigation.target_vx_mps==0 &&
        g_usb_navigation.target_vy_mps==0 && g_usb_navigation.target_wz_radps==0);
    assert(recovery.match_session);
}
static void check_measured_chassis_feedback(void)
{
    /* Independent forward model: logical wheel order LF/RF/LB/RB. This checks
     * the measured inverse against the command convention, not target echo. */
    const float k=60.0f*19.0f/(2.0f*3.14159265358979323846f*0.0775f*sqrtf(2.0f));
    chassis_debug.tick_ms=1u;
    g_usb_navigation.target_vx_mps=-0.123f;
    g_usb_navigation.target_vy_mps=0.234f;
    g_usb_navigation.target_wz_radps=-0.345f;
    for (unsigned angle=0;angle<360;++angle) {
        const float a=(float)angle*0.017453292519943295f;
        const float speeds[]={0.0f,0.2f,CHASSIS_NAV_MAX_SPEED_MPS};
        for (unsigned j=0;j<3;++j) for (int spin=-1;spin<=1;++spin) {
            const float forward=speeds[j]*cosf(a),left=speeds[j]*sinf(a);
            const float turn=(float)spin*3.01559f,rot=0.4145f*turn;
            chassis_debug.wheel_actual_rpm[0]=k*(-forward+left+rot);
            chassis_debug.wheel_actual_rpm[1]=k*(-forward-left-rot);
            chassis_debug.wheel_actual_rpm[2]=k*( forward+left-rot);
            chassis_debug.wheel_actual_rpm[3]=k*( forward-left+rot);
            float vx,vy,wz;uint32_t fault;
            assert(NavigationAdapterGetChassisFeedback(&vx,&vy,&wz,&fault));
            assert(fault==0u);
            assert(fabsf(vx-forward)<0.00001f && fabsf(vy-left)<0.00001f);
            assert(fabsf(wz-turn)<0.00001f);
        }
    }
    const float forward=0.4f,left=-0.2f,turn=1.0f,rot=0.4145f*turn;
    chassis_debug.wheel_actual_rpm[0]=k*(-forward+left+rot);
    chassis_debug.wheel_actual_rpm[1]=k*(-forward-left-rot);
    chassis_debug.wheel_actual_rpm[2]=k*( forward+left-rot);
    chassis_debug.wheel_actual_rpm[3]=k*( forward-left+rot);
    assert(SendChassisFeedback(tick));
    assert(ReadU16(saved_tx+4)==0x8001 && (ReadU16(saved_tx+6)&1u));
    assert(fabsf(ReadFloat32(saved_tx+14)-forward)<0.00001f);
    assert(fabsf(ReadFloat32(saved_tx+18)-left)<0.00001f);
    assert(fabsf(ReadFloat32(saved_tx+22)-turn)<0.00001f);
    finish();
    chassis_debug.feedback_fault_mask=1u;
    float vx,vy,wz;uint32_t fault;
    assert(!NavigationAdapterGetChassisFeedback(&vx,&vy,&wz,&fault) && fault==1u);
    memset((void *)&chassis_debug,0,sizeof(chassis_debug));
    g_usb_navigation.target_vx_mps=g_usb_navigation.target_vy_mps=0;
    g_usb_navigation.target_wz_radps=0;
    puts("PASS: 3240 measured wheel-to-body cases and actual 0x8001 payload; +forward/+left inverse, fault flag and no target echo.");
}
int main(void)
{
    diag=(GimbalNavigationDiagnostics){.big_yaw_online=1,.big_yaw_angle_valid=1,
        .small_yaw_online=1,.pitch_online=1,.big_yaw_ecd=3420,.reference_epoch=1,
        .imu_valid=1,.yaw_state=2,.pitch_state=2};
    NavigationAdapterInit();
    check_measured_chassis_feedback();
    /* Actual adapter conversion must share the remounted chassis-forward zero. */
    const uint16_t calibration_ecd[]={3420u,5468u,1372u,7516u,100u};
    const float calibration_deg[]={0.0f,90.0f,-90.0f,-180.0f,-145.8984375f};
    for (unsigned i=0;i<sizeof(calibration_ecd)/sizeof(calibration_ecd[0]);++i) {
        NavigationDynamicYawFeedback feedback;
        diag.big_yaw_ecd=calibration_ecd[i];
        NavigationAdapterGetDynamicYawFeedback(&feedback);
        assert(feedback.big_yaw_ecd==calibration_ecd[i]);
        assert(fabsf(feedback.big_yaw_relative_deg-calibration_deg[i])<0.0001f);
    }
    diag.big_yaw_ecd=3420u;
    for (uint8_t mode=0;mode<3;++mode) {
        if (mode==2) qualify_and_handshake();
        unsigned old[5]; memcpy(old,counts,sizeof(counts));
        for (unsigned i=0;i<200;++i) pass(mode,i%10==0,i%4==0);
        if (mode<2) assert(!g_usb_navigation.target_active);
        else { assert(g_usb_navigation.target_active); assert(fabsf(g_usb_navigation.target_vx_mps-0.2f)<1e-6f); }
        assert(counts[0]-old[0]>=99);
        assert(counts[1]-old[1]>=40 && counts[1]-old[1]<=60);
        assert(counts[2]-old[2]>=19 && counts[2]-old[2]<=21);
        assert(counts[3]-old[3]>=8);
        assert(counts[4]-old[4]>=19 && counts[4]-old[4]<=21);
    }
    assert(g_usb_navigation.dynamic_yaw_state_epoch==1);
    // A wheel-only outage invalidates recovery, not the encoder reference epoch.
    chassis_debug.feedback_fault_mask=1; pass(2,1,1);
    assert(!g_usb_navigation.target_active);
    chassis_debug.feedback_fault_mask=0;
    for (unsigned i=0;i<198;++i) { pass(2,i%10==0,i%4==0);expect_zero(); }
    assert(g_usb_navigation.dynamic_yaw_state_epoch==1);
    qualify_and_handshake();
    // Preserve the existing payload's 100 ms command timeout while HB stays fresh.
    for (unsigned i=0;i<22;++i) pass(2,i%10==0,0);
    assert(!g_usb_navigation.target_active);
    assert(g_usb_navigation.stop_reason==USB_NAV_STOP_COMMAND_TIMEOUT);
    assert(g_usb_navigation.target_vx_mps==0 && g_usb_navigation.target_vy_mps==0);
    assert(g_usb_navigation.target_stopped_ms-g_usb_navigation.last_nav_rx_ms==105u);
    qualify_and_handshake();
    for (unsigned i=0;i<42;++i) pass(2,0,i%4==0);
    assert(USBNavigationLinkBlocked() && !g_usb_navigation.target_active);
    assert(g_usb_navigation.target_stopped_ms-g_usb_navigation.last_heartbeat_rx_ms==205u);
    for (unsigned i=0;i<10;++i) pass(2,1,1);
    assert(!g_usb_navigation.target_active); // Fresh USB does not rearm in S.
    qualify_and_handshake();assert(!USBNavigationLinkBlocked());
    // A disconnect/reconnect event between task passes must also latch.
    USBNavigation_NotifyDisconnect();
    pass(2,1,1); assert(USBNavigationLinkBlocked() && !g_usb_navigation.target_active);
    pass(2,1,1); assert(!g_usb_navigation.target_active);
    qualify_and_handshake();
    hUsbDeviceFS.dev_state=0;
    pass(2,0,0);expect_zero();
    for (unsigned i=0;i<400;++i) { pass(2,0,0);expect_zero(); }
    assert(recovery.fault_mask&NAV_FAULT_USB);
    hUsbDeviceFS.dev_state=USBD_STATE_CONFIGURED;
    qualify_and_handshake();
    // All hardware/IMU validity faults preserve the session and revoke execution.
    uint8_t *invalidated[]={&diag.big_yaw_online,&diag.small_yaw_online,&diag.pitch_online,
        &diag.big_yaw_angle_valid,&diag.imu_valid};
    for (unsigned f=0;f<sizeof(invalidated)/sizeof(invalidated[0]);++f) {
        *invalidated[f]=0;
        const uint32_t fault_tick=tick;
        pass(2,1,1);expect_zero();assert(tick-fault_tick==5);
        for (unsigned i=0;i<400;++i) { pass(2,i%10==0,i%4==0);expect_zero(); }
        *invalidated[f]=1;
        for (unsigned i=0;i<199;++i) { pass(2,i%10==0,i%4==0);expect_zero(); }
        qualify_and_handshake();
    }
    // RC reconnect while S does not terminate the competition session.
    test_rc_online=0;pass(2,1,1);expect_zero();assert(recovery.nav_switch==2);
    test_rc_online=1;qualify_and_handshake();
    test_rc_online=0;pass(2,1,1);expect_zero();
    test_rc_online=1;pass(1,1,1);
    assert(!recovery.match_session && recovery.nav_switch==0 && g_usb_navigation.session_exit_event);
    qualify_and_handshake();
    test_pause=1;pass(2,1,1);expect_zero();
    assert(recovery.nav_switch==1 && recovery.pause_active && recovery.recovery_state==0);
    for (unsigned i=0;i<220;++i) { test_requested=(i%2);pass(2,1,1);expect_zero(); }
    test_pause=0;qualify_and_handshake();
    pass(1,1,1);assert(!recovery.match_session && recovery.nav_switch==0);
    assert(g_usb_navigation.session_exit_event && !g_usb_navigation.target_active);
    qualify_and_handshake();
    // A one-cycle hardware relapse restarts the full qualification interval.
    for (unsigned pulse=0;pulse<3;++pulse) {
        diag.imu_valid=0;pass(2,1,1);expect_zero();
        diag.imu_valid=1;
        for (unsigned i=0;i<199;++i) { pass(2,i%10==0,i%4==0);expect_zero(); }
    }
    qualify_and_handshake();
    finish(); force_busy=1;
    const uint16_t seq=perception_seq;
    for (unsigned i=0;i<10;++i) pass(2,1,1);
    assert(seq==perception_seq); // BUSY cannot consume a wire sequence.
    force_busy=0;
    for (unsigned i=0;i<20;++i) pass(2,1,1);
    assert(perception_seq!=seq);
    finish();
    // Real 0x0201 parsing and execution: floor the magnitude, never components.
    const float inputs[][3] = {{0,0,0},{0,0,0.5f},
        {0,0,CHASSIS_NAV_MAX_YAW_RATE_RADPS},{0,0,-CHASSIS_NAV_MAX_YAW_RATE_RADPS},
        {0.2f,0,CHASSIS_NAV_MAX_YAW_RATE_RADPS},
        {CHASSIS_NAV_MAX_SPEED_MPS,0,CHASSIS_NAV_MAX_YAW_RATE_RADPS},
        {0.1f,0,0},{-0.03f,0.04f,0},
        {0.4f,0,0},{0.5f,0.5f,0},{CHASSIS_NAV_MAX_SPEED_MPS,0,0},
        {1e-20f,-1e-20f,0}};
    for (unsigned i=0; i<sizeof(inputs)/sizeof(inputs[0]); ++i) {
        nav_vx=inputs[i][0]; nav_vy=inputs[i][1]; nav_wz=inputs[i][2];
        pass(2,1,1);
        assert(g_usb_navigation.target_active);
        assert(g_usb_navigation.rx_vx_mps==nav_vx && g_usb_navigation.rx_vy_mps==nav_vy);
        const float speed=hypotf(nav_vx,nav_vy);
        const float actual=hypotf(g_usb_navigation.target_vx_mps,g_usb_navigation.target_vy_mps);
        const float wanted=speed==0 ? 0 : fmaxf(0.2f,speed);
        assert(fabsf(actual-wanted)<1e-6f && g_usb_navigation.target_wz_radps==nav_wz);
        if (speed>0) {
            assert(fabsf(g_usb_navigation.target_vx_mps/actual-nav_vx/speed)<1e-6f);
            assert(fabsf(g_usb_navigation.target_vy_mps/actual-nav_vy/speed)<1e-6f);
        }
    }
    /* No C-board goal state or unconditional spin: only fresh admitted frames. */
    nav_vx=nav_vy=nav_wz=0;pass(2,1,1);
    assert(g_usb_navigation.target_active && g_usb_navigation.target_wz_radps==0);
    const uint32_t active_count=g_usb_navigation.target_active_count;
    for (unsigned i=0;i<800;++i) {
        nav_wz=fminf(3.01559f,0.8f*0.005f*(float)(i+1));
        pass(2,i%10==0,1);
        assert(g_usb_navigation.target_active && g_usb_navigation.target_vx_mps==0 &&
               g_usb_navigation.target_vy_mps==0 && g_usb_navigation.target_wz_radps==nav_wz);
    }
    for (unsigned phase=0;phase<5;++phase) for (unsigned i=0;i<360;++i) {
        /* Waiting/reached/blocked translation = pure spin; a new goal changes XY
         * only. During translation Jetson rotates fixed world XY into body XY. */
        const float heading=(float)i*0.017453292519943295f;
        const float speed=phase==1 ? 0.4f : phase==2 ? 1.09129f : 0.0f;
        nav_vx=speed*cosf(heading);nav_vy=-speed*sinf(heading);nav_wz=3.01559f;
        pass(2,i%10==0,1);
        assert(g_usb_navigation.target_active && g_usb_navigation.target_wz_radps==3.01559f);
        assert(fabsf(g_usb_navigation.target_vx_mps-nav_vx)<0.000001f &&
               fabsf(g_usb_navigation.target_vy_mps-nav_vy)<0.000001f);
        assert(g_usb_navigation.target_active_count==active_count);
    }
    puts("PASS: fresh zero stays zero; 0.8rad/s2 input ramp, continuous spin with no XY, rotating body XY, changed goals and blocked translation never reset wz.");
    const float invalid[][3]={{1.092f,0,0},{0.8f,0.8f,0},
        {0.4f,0,3.016f},{0.4f,0,-3.016f},
        {0,0,CHASSIS_NAV_MAX_YAW_RATE_RADPS+0.001f},
        {0,0,-CHASSIS_NAV_MAX_YAW_RATE_RADPS-0.001f},
        {0,0,NAN},{0,0,INFINITY},{NAN,0,0},{INFINITY,0,0}};
    for (unsigned i=0; i<sizeof(invalid)/sizeof(invalid[0]); ++i) {
        const uint32_t valid_count=g_usb_navigation.valid_nav_count;
        const uint32_t errors=g_usb_navigation.invalid_field_count;
        nav_vx=invalid[i][0]; nav_vy=invalid[i][1]; nav_wz=invalid[i][2];
        pass(2,1,1);
        assert(g_usb_navigation.valid_nav_count==valid_count);
        assert(g_usb_navigation.invalid_field_count==errors+1);
        assert(nav_ack_status==ACK_INVALID && nav_ack_reason==ACK_REASON_INVALID_VALUE);
    }
    // Explicit stop frames still disable target execution; min speed never revives them.
    uint8_t stop_payload[22]={0}; WriteU16(stop_payload+20,100);
    receive(BuildFrame(MSG_NAV_CMD,0,stop_payload,sizeof(stop_payload),rx_data));
    pass(2,1,0);
    assert(!g_usb_navigation.target_active && g_usb_navigation.target_vx_mps==0 &&
           g_usb_navigation.target_vy_mps==0 && g_usb_navigation.target_wz_radps==0);
    finish();
    puts("PASS: navigation zero/pure rotation, 0.2m/s magnitude floor, direction/sign, remote-aligned max, diagonal rejection, nonfinite input and STOP/timeout preservation.");
    printf("PASS: production USB+adapter competition recovery: three modes, fault stop <=5ms model, S retained through 2000ms faults, >=1000ms stable, fresh edge+zero handshake, RC unknown, Pause/exit/STOP, 100ms timeout, real 0x8003 and 0x8004/0x8006. counts=%u/%u/%u/%u/%u\n",counts[0],counts[1],counts[2],counts[3],counts[4]);
}
