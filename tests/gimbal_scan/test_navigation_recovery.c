#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "navigation_recovery.h"
static NavigationRecoveryState s;
static uint32_t tick;
static void step(uint8_t online,uint8_t mode,uint8_t pause,uint32_t fault)
{ NavigationRecoveryStep(&s,tick,online,mode,pause,fault); }
static void stable(void)
{
    const uint32_t start=tick;
    step(1,2,0,0);
    assert(!s.stable_confirmed);
    for (unsigned i=0;i<199;++i) { tick+=5;step(1,2,0,0);assert(!s.stable_confirmed); }
    tick+=5;step(1,2,0,0);
    assert(s.stable_confirmed && s.recovery_state==NAV_RECOVERY_NEW_COMMAND);
    assert(tick-start==1000);
}
static void handshake(void)
{
    assert(!NavigationRecoveryCommand(&s,0,0));
    NavigationRecoveryHeartbeat(&s,0);
    NavigationRecoveryHeartbeat(&s,1);
    assert(!NavigationRecoveryCommand(&s,0,0));
    assert(NavigationRecoveryCommand(&s,0,1)==1);
    assert(s.recovery_state==NAV_RECOVERY_NEW_COMMAND);
    assert(NavigationRecoveryCommand(&s,0,0)==2);
    assert(s.recovery_state==NAV_RECOVERY_NORMAL);
}
int main(void)
{
    step(0,0,0,0);assert(s.nav_switch==2 && !s.match_session);
    step(1,2,0,0);stable();handshake();
    const uint32_t faults[]={NAV_FAULT_IMU,NAV_FAULT_BIG_YAW,NAV_FAULT_SMALL_YAW,
        NAV_FAULT_PITCH,NAV_FAULT_WHEELS,NAV_FAULT_REFERENCE,NAV_FAULT_HEARTBEAT,
        NAV_FAULT_COMMAND,NAV_FAULT_USB,NAV_FAULT_AXIS};
    for (unsigned i=0;i<sizeof(faults)/sizeof(faults[0]);++i) {
        tick+=5;step(1,2,0,faults[i]);
        assert(s.match_session && s.recovery_state==NAV_RECOVERY_WAIT);
        for (unsigned n=0;n<500;++n) {
            tick+=5;step(1,2,0,faults[i]);
            NavigationRecoveryHeartbeat(&s,0);NavigationRecoveryHeartbeat(&s,1);
            assert(!NavigationRecoveryCommand(&s,0,1));
            assert(!NavigationRecoveryCommand(&s,0,0));
        }
        tick+=5;stable();handshake();
    }
    tick+=5;step(0,0,0,0);
    assert(s.match_session && s.nav_switch==2 && s.recovery_state==NAV_RECOVERY_WAIT);
    tick+=5;stable();handshake(); // Still physically S after RC reconnect.
    tick+=5;step(1,2,1,0);
    assert(s.match_session && s.nav_switch==1 && s.pause_active && s.recovery_state==0);
    for (unsigned n=0;n<500;++n) {
        tick+=5;step(1,2,1,0);
        NavigationRecoveryHeartbeat(&s,0);NavigationRecoveryHeartbeat(&s,1);
        assert(!NavigationRecoveryCommand(&s,0,1));
    }
    tick+=5;stable();
    NavigationRecoveryHeartbeat(&s,1); // Pause-time handshake was discarded.
    assert(!NavigationRecoveryCommand(&s,0,1));handshake();
    // Every new fault breaks the full stable interval.
    tick+=5;step(1,2,0,NAV_FAULT_IMU);
    for (unsigned pulse=0;pulse<5;++pulse) {
        tick+=5;step(1,2,0,0);
        tick+=995;step(1,2,0,0);assert(!s.stable_confirmed);
        tick+=1;step(1,2,0,NAV_FAULT_IMU);
    }
    tick+=5;stable();handshake();
    assert(!NavigationRecoveryCommand(&s,1,1));
    assert(s.explicit_stop && s.match_session);
    assert(!NavigationRecoveryCommand(&s,0,0));
    handshake(); // Only a new disable/enable + zero can supersede explicit STOP.
    tick+=5;step(1,1,0,0);
    assert(!s.match_session && s.nav_switch==0 && s.recovery_state==0);
    NavigationRecoveryHeartbeat(&s,0);NavigationRecoveryHeartbeat(&s,1);
    assert(!NavigationRecoveryCommand(&s,0,1));
    tick+=5;step(0,2,0,0);assert(!s.match_session && s.nav_switch==2);
    tick+=5;step(1,2,0,0);stable();handshake();
    // Unsigned wrap does not shorten the one-second check.
    s=(NavigationRecoveryState){0};tick=UINT32_MAX-500;stable();
    uint8_t p[20];
    s=(NavigationRecoveryState){.sample_time_ms=0x11223344,.rc_online=1,.nav_switch=1,
        .match_session=1,.recovery_state=4,.fault_mask=0x100};
    NavigationRecoveryPack(&s,0x1234,0x55667788,p);
    const uint8_t expected[20]={0x34,0x12,0x88,0x77,0x66,0x55,0x44,0x33,0x22,0x11,
        1,1,1,0,1,4,0,1,0,0};
    assert(!memcmp(p,expected,20));
    puts("PASS: production competition sessions, unknown RC vs exit/Pause, ten 2500ms permanent fault holds, exact 1000ms recovery, jitter resets, new edge+zero+new command, explicit STOP and exact 0x8006.");
}
