#ifndef USB_NAVIGATION_H
#define USB_NAVIGATION_H

#include <stdint.h>
#include "navigation_recovery.h"

typedef enum
{
    USB_NAV_STOP_STARTUP = 0,
    USB_NAV_STOP_ACTIVE = 1,
    USB_NAV_STOP_FRAME = 2,
    USB_NAV_STOP_HEARTBEAT_TIMEOUT = 3,
    USB_NAV_STOP_COMMAND_TIMEOUT = 4,
    USB_NAV_STOP_NOT_REQUESTED = 5,
    USB_NAV_STOP_NOT_AUTHORIZED = 6,
    USB_NAV_STOP_INVALID = 7
} UsbNavStopReason;

enum
{
    USB_NAV_AUTH_FAULT_RC_OFFLINE      = 1u << 0,
    USB_NAV_AUTH_FAULT_SWITCH_NOT_DOWN = 1u << 1,
    USB_NAV_AUTH_FAULT_PAUSE           = 1u << 2,
    USB_NAV_AUTH_FAULT_BIG_YAW_CAN     = 1u << 3,
    USB_NAV_AUTH_FAULT_SMALL_YAW_CAN   = 1u << 4,
    USB_NAV_AUTH_FAULT_PITCH_CAN       = 1u << 5,
    USB_NAV_AUTH_FAULT_GIMBAL_STATE    = 1u << 6,
    USB_NAV_AUTH_FAULT_BIG_YAW_HOLD    = 1u << 7,
    USB_NAV_AUTH_FAULT_SMALL_YAW_ZERO  = 1u << 8,
    USB_NAV_AUTH_FAULT_PITCH_ZERO      = 1u << 9,
    USB_NAV_AUTH_FAULT_HOLD_NOT_ACQUIRED = 1u << 10,
    USB_NAV_AUTH_FAULT_WHEEL_FEEDBACK  = 1u << 11,
    USB_NAV_AUTH_FAULT_BIG_YAW_ANGLE   = 1u << 12,
    USB_NAV_AUTH_FAULT_RECOVERY_NOT_READY = 1u << 13,
    USB_NAV_AUTH_FAULT_RECOVERY_REARM  = 1u << 14,
    USB_NAV_AUTH_FAULT_LINK_REARM      = 1u << 15
};

/* Navigation runtime diagnostics. Position-hold error remains observable only;
 * authorization additionally gates on dynamic big-yaw angle, four-wheel
 * feedback and the explicit recovery/re-arm state. */
typedef struct
{
    volatile uint32_t firmware_build_id;
    volatile uint32_t diagnostic_revision;
    volatile uint8_t navigation_authorized;
    volatile uint8_t feedback_enabled;
    volatile uint8_t physical_rc_online;
    volatile uint8_t physical_nav_switch;
    volatile uint8_t physical_mode_switch;
    volatile uint8_t physical_pause;

    /* Live physical authorization diagnostics for debugger inspection. */
    volatile uint32_t authorization_fault_bits;
    volatile uint32_t gimbal_diagnostic_bits;
    volatile uint32_t big_yaw_feedback_age_ms;
    volatile uint32_t small_yaw_feedback_age_ms;
    volatile uint32_t pitch_feedback_age_ms;
    volatile uint32_t big_yaw_violation_ms;
    volatile int32_t big_yaw_error_cdeg;
    volatile int32_t small_yaw_error_cdeg;
    volatile int32_t pitch_error_cdeg;
    volatile uint16_t big_yaw_ecd;
    volatile uint16_t small_yaw_ecd;
    volatile uint16_t pitch_ecd;
    volatile uint8_t gimbal_hold_acquired;
    volatile uint8_t gimbal_hold_healthy;
    volatile uint8_t gimbal_hold_fault_latched;
    volatile uint16_t dynamic_yaw_valid_bits;
    volatile uint16_t dynamic_yaw_state_epoch;
    volatile uint8_t recovery_initialized;
    volatile uint8_t recovery_rearm_required;

    /* Snapshot captured when an executing target stops. */
    volatile uint8_t latched_stop_reason;
    volatile uint32_t latched_stop_tick_ms;
    volatile uint32_t latched_authorization_fault_bits;
    volatile uint32_t latched_gimbal_diagnostic_bits;
    volatile uint32_t latched_big_yaw_feedback_age_ms;
    volatile uint32_t latched_small_yaw_feedback_age_ms;
    volatile uint32_t latched_pitch_feedback_age_ms;
    volatile uint32_t latched_big_yaw_violation_ms;
    volatile int32_t latched_big_yaw_error_cdeg;
    volatile int32_t latched_small_yaw_error_cdeg;
    volatile int32_t latched_pitch_error_cdeg;
    volatile uint16_t latched_big_yaw_ecd;
    volatile uint16_t latched_small_yaw_ecd;
    volatile uint16_t latched_pitch_ecd;
    volatile uint8_t latched_physical_mode_switch;
    volatile uint8_t latched_physical_pause;
    volatile uint8_t latched_gimbal_hold_fault;

    volatile uint16_t heartbeat_seq;
    volatile uint16_t heartbeat_flags;
    volatile uint8_t requested_control;
    volatile uint8_t jetson_state;
    volatile uint32_t last_heartbeat_rx_ms;
    volatile uint32_t heartbeat_age_ms;
    volatile uint8_t heartbeat_fresh;

    volatile uint16_t nav_seq;
    volatile uint16_t nav_flags;
    volatile uint8_t nav_mode;
    volatile uint16_t nav_timeout_ms;
    volatile uint32_t last_nav_rx_ms;
    volatile uint32_t nav_age_ms;
    volatile uint8_t nav_fresh;
    volatile float rx_vx_mps;
    volatile float rx_vy_mps;
    volatile float rx_wz_radps;

    volatile float target_vx_mps;
    volatile float target_vy_mps;
    volatile float target_wz_radps;
    volatile uint8_t target_active;
    volatile uint8_t control_source;
    volatile uint8_t chassis_mode;
    volatile uint8_t stop_reason;
    volatile uint32_t target_started_ms;
    volatile uint32_t target_stopped_ms;
    volatile uint32_t target_active_count;
    volatile uint32_t target_stop_count;

    volatile uint32_t valid_heartbeat_count;
    volatile uint32_t valid_nav_count;
    volatile uint32_t invalid_field_count;
    volatile uint32_t crc8_error_count;
    volatile uint32_t crc16_error_count;
    volatile uint32_t length_error_count;
    volatile uint32_t ring_overflow_count;

    /* USB feedback timing/transport diagnostics. These counters are exposed
     * for debugger inspection and must be measured on the board, not inferred. */
    volatile uint32_t usb_task_call_count;
    volatile uint32_t feedback_task_call_count;
    volatile uint32_t feedback_tx_success_count;
    volatile uint32_t feedback_tx_busy_count;
    volatile uint32_t feedback_tx_complete_count;
    volatile uint32_t gimbal_feedback_task_call_count;
    volatile uint32_t gimbal_feedback_tx_success_count;
    volatile uint32_t gimbal_feedback_tx_busy_count;
    volatile uint32_t gimbal_feedback_tx_complete_count;
    volatile uint32_t ack_tx_success_count;
    volatile uint32_t ack_tx_busy_count;
    volatile uint32_t ack_tx_complete_count;
    volatile uint32_t tx_not_configured_count;
    volatile uint32_t tx_complete_count;
    volatile uint32_t tx_complete_unmatched_count;
    volatile uint32_t feedback_last_attempt_ms;
    volatile uint32_t feedback_last_success_ms;
    volatile uint32_t feedback_max_attempt_gap_ms;
    volatile uint32_t feedback_max_success_gap_ms;
    volatile uint16_t feedback_last_flags;
    volatile uint32_t gimbal_feedback_last_attempt_ms;
    volatile uint32_t gimbal_feedback_last_success_ms;
    volatile uint32_t gimbal_feedback_max_attempt_gap_ms;
    volatile uint32_t gimbal_feedback_max_success_gap_ms;

    volatile uint32_t robot_loop_call_count;
    volatile uint32_t robot_loop_last_us;
    volatile uint32_t robot_loop_max_us;
    volatile uint32_t robot_loop_max_start_gap_us;
    volatile uint8_t link_rearm_required;
    volatile uint32_t link_loss_count;
    volatile uint32_t perception_tx_success_count;
    volatile uint32_t perception_tx_busy_count;
    volatile uint32_t perception_tx_complete_count;
    volatile uint32_t recovery_tx_success_count;
    volatile uint32_t recovery_tx_busy_count;
    volatile uint32_t recovery_tx_complete_count;
    volatile uint8_t match_session;
    volatile uint8_t recovery_state;
    volatile uint32_t recovery_fault_mask;
    volatile uint8_t session_exit_event;
} UsbNavigationState;

extern volatile UsbNavigationState g_usb_navigation;

void USBNavigation_Init(void);
void USBNavigation_Task(void);
void USBNavigation_RecordRobotLoop(uint64_t start_us, uint64_t finish_us);
void USBNavigation_NotifyDisconnect(void);
uint8_t USBNavigationLinkBlocked(void);
uint8_t USBNavigationScanHoldRequested(void);

#endif

