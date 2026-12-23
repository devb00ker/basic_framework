#ifndef NAVIGATION_RECOVERY_H
#define NAVIGATION_RECOVERY_H
#include <stdint.h>

#define NAV_RECOVERY_STABLE_MS 1000u
typedef enum {
    NAV_RECOVERY_DISABLED=0, NAV_RECOVERY_NORMAL=1, NAV_RECOVERY_WAIT=2,
    NAV_RECOVERY_STABILIZING=3, NAV_RECOVERY_NEW_COMMAND=4
} NavigationRecoveryMode;
enum {
    NAV_FAULT_RC=1u<<0, NAV_FAULT_NOT_S=1u<<1, NAV_FAULT_PAUSE=1u<<2,
    NAV_FAULT_USB=1u<<3, NAV_FAULT_HEARTBEAT=1u<<4, NAV_FAULT_COMMAND=1u<<5,
    NAV_FAULT_WHEELS=1u<<6, NAV_FAULT_BIG_YAW=1u<<7, NAV_FAULT_SMALL_YAW=1u<<8,
    NAV_FAULT_PITCH=1u<<9, NAV_FAULT_IMU=1u<<10, NAV_FAULT_REFERENCE=1u<<11,
    NAV_FAULT_AXIS=1u<<12, NAV_FAULT_GIMBAL_WAIT=1u<<13, NAV_FAULT_STOP=1u<<14
};
typedef struct {
    uint32_t sample_time_ms, fault_mask, stable_since_ms;
    uint8_t rc_online, nav_switch, pause_active, match_session, recovery_state;
    uint8_t stable_running, stable_confirmed, disable_seen, enable_seen, zero_seen;
    uint8_t explicit_stop;
} NavigationRecoveryState;

/* Offline RC means unknown, never an observed exit from the physical S detent. */
void NavigationRecoveryStep(NavigationRecoveryState *s, uint32_t now,
                           uint8_t online, uint8_t mode_switch, uint8_t pause,
                           uint32_t live_faults);
void NavigationRecoveryHeartbeat(NavigationRecoveryState *s, uint8_t navigation_requested);
/* 0=discarded/STOP, 1=zero handshake, 2=fresh executable command. */
uint8_t NavigationRecoveryCommand(NavigationRecoveryState *s, uint8_t stop, uint8_t zero);
void NavigationRecoveryInvalidate(NavigationRecoveryState *s);
void NavigationRecoveryPack(const NavigationRecoveryState *s, uint16_t seq,
                            uint32_t sender_ms, uint8_t payload[20]);
#endif
