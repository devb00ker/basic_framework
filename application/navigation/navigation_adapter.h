#ifndef NAVIGATION_ADAPTER_H
#define NAVIGATION_ADAPTER_H

#include <stdint.h>

typedef struct
{
    uint32_t sample_time_ms;
    uint16_t big_yaw_ecd;
    float big_yaw_relative_deg;
    float big_yaw_rate_degps;
    uint16_t small_yaw_ecd;
    uint16_t pitch_ecd;
    uint16_t valid_bits;
    uint16_t state_epoch;
} NavigationDynamicYawFeedback;

void NavigationAdapterInit(void);
void NavigationAdapterTask(void);
void NavigationAdapterRecordRobotLoop(uint64_t start_us, uint64_t finish_us);
void NavigationAdapterSetRemoteState(uint8_t online, uint8_t navigation_switch,
                                    uint8_t remote_mode, uint8_t remote_spin,
                                    uint8_t mode_switch, uint8_t pause);
void NavigationAdapterGetCommand(float *vx_mps, float *vy_mps, float *wz_radps,
                                uint8_t *active);
uint8_t NavigationAdapterIsRemoteMode(void);

/* Runtime state and feedback consumed by the frozen USB v1.0 wire protocol. */
uint8_t NavigationAdapterIsRemoteOnline(void);
uint32_t NavigationAdapterRecoveryFaults(void);
uint8_t NavigationAdapterIsAuthorized(void);
uint8_t NavigationAdapterIsRemoteSpinActive(void);
uint8_t NavigationAdapterGetChassisFeedback(float *vx_mps, float *vy_mps,
                                     float *wz_radps, uint32_t *fault_mask);
void NavigationAdapterGetDynamicYawFeedback(
    NavigationDynamicYawFeedback *feedback);

#endif

