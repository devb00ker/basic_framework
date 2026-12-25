#ifndef GIMBAL_SCAN_H
#define GIMBAL_SCAN_H

#include <stdint.h>

/* Operator confirmed a slip ring and unlimited big-yaw rotation on 2026-12-16.
 * Initial commissioning values, not measured/accepted mechanical limits. */
#define GIMBAL_SEARCH_RATE_DPS 120.0f /* Ground-frame yaw rate: one revolution per 3 seconds. */
#define GIMBAL_SCAN_MANUAL_RATE_DPS 15.0f
#define GIMBAL_SCAN_ACCEL_DPS2 90.0f
#define GIMBAL_TRACK_MAX_RATE_DPS 90.0f
#define GIMBAL_TRACK_KP 5.0f
#define GIMBAL_AIM_TIMEOUT_MS 100u
#define GIMBAL_LOST_HOLD_MS 500u
#define GIMBAL_SCAN_FEEDBACK_TIMEOUT_MS 30u
#define GIMBAL_SCAN_RECOVERY_MS 1000u

typedef enum {
    GIMBAL_SCAN_DISABLED = 0, GIMBAL_SCAN_SEARCH = 1, GIMBAL_SCAN_TRACK = 2,
    GIMBAL_SCAN_HOLD = 3, GIMBAL_SCAN_MANUAL = 4, GIMBAL_SCAN_FAULT = 5
} GimbalScanMode;

enum {
    GIMBAL_SCAN_FAULT_YAW_FEEDBACK = 1u << 0,
    GIMBAL_SCAN_FAULT_PITCH_FEEDBACK = 1u << 1,
    GIMBAL_SCAN_FAULT_AXIS_RANGE = 1u << 2,
    GIMBAL_SCAN_FAULT_IMU = 1u << 3,
    GIMBAL_SCAN_FAULT_TIMING = 1u << 4,
    GIMBAL_SCAN_FAULT_REARM = 1u << 5,
    GIMBAL_SCAN_FAULT_LINK = 1u << 6,
    GIMBAL_SCAN_FAULT_PAUSE = 1u << 7
};

typedef struct {
    float yaw_world_deg;       /* CCW positive, in the C-board continuous IMU frame. */
    float pitch_joint_deg;     /* Muzzle up positive; existing pitch soft limits apply. */
    uint32_t sample_time_ms;   /* C-board reception tick of a NEW target packet. */
    uint8_t seen;
    uint8_t valid;
} GimbalAimTarget;

typedef struct {
    uint8_t enabled, auto_requested, manual_override, ready, angle_valid, link_blocked, stop_requested;
    uint32_t faults;
    float manual_rate_dps;
    float aim_heading_deg; /* IMU ground heading; chassis compensation is in CoordinateYaw. */
    GimbalAimTarget aim;
} GimbalScanInput;

typedef struct {
    uint32_t sample_time_ms;
    uint32_t fault_mask;
    uint32_t lost_since_ms;
    float requested_yaw_rate_degps; /* Ground-frame rate after arbitration and slew. */
    uint16_t state_bits;
    uint8_t scan_mode;
    uint8_t aim_valid;
    uint8_t lost_pending;
    uint8_t fault_latched;
    uint8_t recovery_timing;
    uint32_t recovery_since_ms;
} GimbalScanState;

void GimbalScanStep(GimbalScanState *state, const GimbalScanInput *in,
                    uint32_t now, float dt);

/* 22-byte 0x8004 payload, independent of compiler packing and CPU alignment. */
void GimbalScanPackFeedback(const GimbalScanState *state, uint16_t seq,
                           uint32_t sender_time_ms, uint8_t payload[22]);

#endif
