#include "navigation_recovery.h"

void NavigationRecoveryInvalidate(NavigationRecoveryState *s)
{
    s->stable_running=s->stable_confirmed=0u;
    s->disable_seen=s->enable_seen=s->zero_seen=0u;
    s->recovery_state=s->match_session ? NAV_RECOVERY_WAIT : NAV_RECOVERY_DISABLED;
}

void NavigationRecoveryStep(NavigationRecoveryState *s, uint32_t now,
                           uint8_t online, uint8_t mode, uint8_t pause,
                           uint32_t faults)
{
    s->sample_time_ms=now;
    s->rc_online=!!online;
    s->nav_switch=online && mode<=2u ? (mode==2u ? 1u : 0u) : 2u;
    s->pause_active=online ? !!pause : 0u; /* Unknown RC is identified separately. */
    if (!online) faults|=NAV_FAULT_RC;
    if (s->nav_switch==2u) faults|=NAV_FAULT_RC;
    if (s->nav_switch==0u) faults|=NAV_FAULT_NOT_S;
    if (s->pause_active) faults|=NAV_FAULT_PAUSE;
    if (s->nav_switch==0u) {
        s->match_session=0u;
        NavigationRecoveryInvalidate(s);
        s->explicit_stop=0u;
    } else if (s->nav_switch==1u && !s->match_session) {
        s->match_session=1u;
        NavigationRecoveryInvalidate(s);
    }
    if (!s->match_session || s->pause_active) {
        NavigationRecoveryInvalidate(s);
        s->recovery_state=NAV_RECOVERY_DISABLED;
    } else if (faults) {
        NavigationRecoveryInvalidate(s);
    } else if (!s->stable_confirmed) {
        if (!s->stable_running) { s->stable_running=1u; s->stable_since_ms=now; }
        s->recovery_state=NAV_RECOVERY_STABILIZING;
        if ((uint32_t)(now-s->stable_since_ms)>=NAV_RECOVERY_STABLE_MS) {
            s->stable_confirmed=1u;
            s->recovery_state=NAV_RECOVERY_NEW_COMMAND;
        }
    }
    s->fault_mask=faults | (s->explicit_stop ? NAV_FAULT_STOP : 0u);
}

void NavigationRecoveryHeartbeat(NavigationRecoveryState *s, uint8_t requested)
{
    if (!s->match_session || !s->rc_online || s->nav_switch!=1u || s->pause_active) return;
    if (!requested) {
        s->disable_seen=1u;
        s->enable_seen=s->zero_seen=0u;
        if (s->recovery_state==NAV_RECOVERY_NORMAL)
            s->recovery_state=NAV_RECOVERY_NEW_COMMAND;
    } else if (s->disable_seen && s->stable_confirmed) {
        s->disable_seen=0u;
        s->enable_seen=1u;
        s->explicit_stop=0u;
        s->fault_mask&=~(uint32_t)NAV_FAULT_STOP;
    } else s->disable_seen=0u; /* Consume premature enable, never replay it later. */
}

uint8_t NavigationRecoveryCommand(NavigationRecoveryState *s, uint8_t stop, uint8_t zero)
{
    if (stop) {
        if (!s->explicit_stop) {
            s->disable_seen=s->enable_seen=s->zero_seen=0u;
            s->explicit_stop=1u;
        }
        s->fault_mask|=NAV_FAULT_STOP;
        if (s->stable_confirmed) s->recovery_state=NAV_RECOVERY_NEW_COMMAND;
        return 0u;
    }
    if (!s->stable_confirmed || !s->enable_seen || s->explicit_stop ||
        !s->rc_online || s->nav_switch!=1u || s->pause_active) return 0u;
    if (!s->zero_seen) {
        if (!zero) return 0u;
        s->zero_seen=1u;
        return 1u; /* Never execute a command from the same packet as the handshake. */
    }
    s->recovery_state=NAV_RECOVERY_NORMAL;
    return 2u;
}

static void U16(uint8_t *p,uint16_t x) { p[0]=(uint8_t)x;p[1]=(uint8_t)(x>>8); }
static void U32(uint8_t *p,uint32_t x) { for (unsigned i=0;i<4;++i) p[i]=(uint8_t)(x>>(8u*i)); }
void NavigationRecoveryPack(const NavigationRecoveryState *s, uint16_t seq,
                            uint32_t sender_ms,uint8_t p[20])
{
    U16(p,seq); U32(p+2,sender_ms); U32(p+6,s->sample_time_ms);
    p[10]=1u; p[11]=s->rc_online; p[12]=s->nav_switch; p[13]=s->pause_active;
    p[14]=s->match_session; p[15]=s->recovery_state; U32(p+16,s->fault_mask);
}
