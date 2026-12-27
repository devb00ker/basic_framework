#include "navigation_adapter.h"

#include <math.h>

#include "chassis.h"
#include "gimbal.h"
#include "stm32f4xx_hal.h"
#include "usb_navigation.h"

#define NAV_SQRT_2            1.41421356237f
#define NAV_WHEEL_RADIUS_M    0.0775f
#define NAV_REDUCTION_RATIO   19.0f
#define NAV_ROTATION_ARM_M    (0.1895f + 0.2250f)
#define NAV_TWO_PI            6.28318530718f
#define BIG_YAW_ZERO_ECD       3420u /* Remounted mechanical zero; keep aligned with YAW_CHASSIS_ALIGN_ECD. */
#define GIMBAL_ECD_COUNTS      8192
#define GIMBAL_DEG_PER_COUNT   (360.0f / (float)GIMBAL_ECD_COUNTS)
#define RECOVERY_STABLE_MS     100u

enum
{
    DYNAMIC_YAW_VALID_BIG_YAW_CAN = 1u << 0,
    DYNAMIC_YAW_VALID_SMALL_YAW_CAN = 1u << 1,
    DYNAMIC_YAW_VALID_PITCH_CAN = 1u << 2,
    DYNAMIC_YAW_VALID_RELATIVE_ANGLE = 1u << 3,
    DYNAMIC_YAW_VALID_ANGULAR_RATE = 1u << 4,
    DYNAMIC_YAW_VALID_RECOVERY_INITIALIZED = 1u << 5
};

static volatile uint8_t remote_online;
static volatile uint8_t navigation_switch;
static volatile uint8_t remote_mode;
static volatile uint8_t remote_spin;
static volatile uint8_t remote_mode_switch;
static volatile uint8_t remote_pause;
static uint8_t dynamic_state_was_valid;
static uint8_t dynamic_state_ever_initialized;
static uint8_t recovery_initialized;
static uint8_t recovery_rearm_required;
static uint32_t recovery_stable_since_ms;
static uint16_t dynamic_state_epoch;

static int16_t WrappedEcdDelta(uint16_t ecd, uint16_t reference)
{
    int32_t delta = (int32_t)ecd - (int32_t)reference;
    if (delta >= 4096) delta -= GIMBAL_ECD_COUNTS;
    else if (delta < -4096) delta += GIMBAL_ECD_COUNTS;
    return (int16_t)delta;
}

static uint8_t DynamicYawAngleValid(
    const volatile GimbalNavigationDiagnostics *diag)
{
    return diag->big_yaw_online && diag->big_yaw_angle_valid &&
           diag->big_yaw_ecd < GIMBAL_ECD_COUNTS;
}

static uint8_t WheelFeedbackValid(void)
{
    return chassis_debug.tick_ms != 0u && chassis_debug.feedback_fault_mask == 0u;
}

static void UpdateRecoveryState(uint32_t now,
                                const volatile GimbalNavigationDiagnostics *diag)
{
    dynamic_state_epoch = diag->reference_epoch;
    const uint8_t combined_valid = DynamicYawAngleValid(diag) && WheelFeedbackValid();

    if (!combined_valid)
    {
        if (dynamic_state_was_valid || dynamic_state_ever_initialized)
            recovery_rearm_required = 1u;
        recovery_initialized = 0u;
        recovery_stable_since_ms = 0u;
    }
    else
    {
        if (!dynamic_state_was_valid)
            recovery_stable_since_ms = now;
        if (!recovery_initialized &&
            (uint32_t)(now - recovery_stable_since_ms) >= RECOVERY_STABLE_MS)
        {
            recovery_initialized = 1u;
            dynamic_state_ever_initialized = 1u;
            /* Recovery validity is bit5. Wheel/CAN outages do not change the
             * calibrated absolute encoder reference or its epoch. */
        }
    }
    dynamic_state_was_valid = combined_valid;

    /* Dynamic-angle validity recovers truthfully. Competition authorization
     * additionally requires the independent one-second recovery/zero handshake. */
    if (recovery_initialized) recovery_rearm_required = 0u;

    g_usb_navigation.dynamic_yaw_valid_bits =
        (DynamicYawAngleValid(diag) ?
            (DYNAMIC_YAW_VALID_BIG_YAW_CAN |
             DYNAMIC_YAW_VALID_RELATIVE_ANGLE) : 0u) |
        (DynamicYawAngleValid(diag) && isfinite(diag->big_yaw_rate_degps) ?
            DYNAMIC_YAW_VALID_ANGULAR_RATE : 0u) |
        (diag->small_yaw_online ? DYNAMIC_YAW_VALID_SMALL_YAW_CAN : 0u) |
        (diag->pitch_online ? DYNAMIC_YAW_VALID_PITCH_CAN : 0u) |
        (recovery_initialized ? DYNAMIC_YAW_VALID_RECOVERY_INITIALIZED : 0u);
    g_usb_navigation.dynamic_yaw_state_epoch = dynamic_state_epoch;
    g_usb_navigation.recovery_initialized = recovery_initialized;
    g_usb_navigation.recovery_rearm_required = recovery_rearm_required;
}

void NavigationAdapterInit(void)
{
    remote_online = 0u;
    navigation_switch = 0u;
    remote_mode = 0u;
    remote_spin = 0u;
    remote_mode_switch = 0u;
    remote_pause = 0u;
    dynamic_state_was_valid = 0u;
    dynamic_state_ever_initialized = 0u;
    recovery_initialized = 0u;
    recovery_rearm_required = 0u;
    recovery_stable_since_ms = 0u;
    dynamic_state_epoch = 1u; /* Fixed reference for this boot; never per revolution. */
    USBNavigation_Init();
}

void NavigationAdapterTask(void)
{
    USBNavigation_Task();
}

void NavigationAdapterRecordRobotLoop(uint64_t start_us, uint64_t finish_us)
{
    USBNavigation_RecordRobotLoop(start_us, finish_us);
}

void NavigationAdapterSetRemoteState(uint8_t online, uint8_t nav_switch,
                                    uint8_t is_remote_mode, uint8_t is_remote_spin,
                                    uint8_t mode_switch, uint8_t pause)
{
    remote_online = online;
    navigation_switch = nav_switch;
    remote_mode = is_remote_mode;
    remote_spin = is_remote_spin;
    remote_mode_switch = mode_switch;
    remote_pause = pause;
    g_usb_navigation.physical_rc_online = online;
    g_usb_navigation.physical_nav_switch = nav_switch;
    g_usb_navigation.physical_mode_switch = mode_switch;
    g_usb_navigation.physical_pause = pause;
}

void NavigationAdapterGetCommand(float *vx_mps, float *vy_mps, float *wz_radps,
                                uint8_t *active)
{
    *vx_mps = g_usb_navigation.target_vx_mps;
    *vy_mps = g_usb_navigation.target_vy_mps;
    *wz_radps = g_usb_navigation.target_wz_radps;
    *active = g_usb_navigation.target_active;
}

uint8_t NavigationAdapterIsRemoteMode(void)
{
    return remote_online && remote_mode;
}

uint8_t NavigationAdapterIsRemoteOnline(void)
{
    return remote_online;
}

uint8_t NavigationAdapterIsAuthorized(void)
{
    /* Legacy physical/angle subgate. The USB competition recovery gate also
     * checks live IMU/all axes, stable health and the fresh-command handshake.
     * Mechanical zero-position error is diagnostic after startup homing. */
    const uint8_t hold_healthy = GimbalNavigationHoldHealthy();
    const volatile GimbalNavigationDiagnostics *diag = GimbalNavigationGetDiagnostics();
    uint32_t authorization_faults = 0u;
    uint32_t gimbal_faults = 0u;

    g_usb_navigation.big_yaw_feedback_age_ms = diag->big_yaw_feedback_age_ms;
    g_usb_navigation.small_yaw_feedback_age_ms = diag->small_yaw_feedback_age_ms;
    g_usb_navigation.pitch_feedback_age_ms = diag->pitch_feedback_age_ms;
    g_usb_navigation.big_yaw_violation_ms = diag->big_yaw_violation_ms;
    g_usb_navigation.big_yaw_error_cdeg = diag->big_yaw_error_cdeg;
    g_usb_navigation.small_yaw_error_cdeg = diag->small_yaw_error_cdeg;
    g_usb_navigation.pitch_error_cdeg = diag->pitch_error_cdeg;
    g_usb_navigation.big_yaw_ecd = diag->big_yaw_ecd;
    g_usb_navigation.small_yaw_ecd = diag->small_yaw_ecd;
    g_usb_navigation.pitch_ecd = diag->pitch_ecd;
    g_usb_navigation.gimbal_hold_acquired = diag->hold_acquired;
    g_usb_navigation.gimbal_hold_healthy = diag->hold_healthy;
    g_usb_navigation.gimbal_hold_fault_latched = diag->hold_fault_latched;

    UpdateRecoveryState(HAL_GetTick(), diag);

    if (!remote_online) authorization_faults |= USB_NAV_AUTH_FAULT_RC_OFFLINE;
    if (!navigation_switch || remote_mode_switch != 2u)
        authorization_faults |= USB_NAV_AUTH_FAULT_SWITCH_NOT_DOWN;
    if (remote_pause) authorization_faults |= USB_NAV_AUTH_FAULT_PAUSE;
    if (!WheelFeedbackValid()) authorization_faults |= USB_NAV_AUTH_FAULT_WHEEL_FEEDBACK;
    if (!DynamicYawAngleValid(diag)) authorization_faults |= USB_NAV_AUTH_FAULT_BIG_YAW_ANGLE;
    if (!recovery_initialized) authorization_faults |= USB_NAV_AUTH_FAULT_RECOVERY_NOT_READY;
    if (recovery_rearm_required) authorization_faults |= USB_NAV_AUTH_FAULT_RECOVERY_REARM;
    if (USBNavigationLinkBlocked()) authorization_faults |= USB_NAV_AUTH_FAULT_LINK_REARM;
    if (!diag->big_yaw_online) gimbal_faults |= USB_NAV_AUTH_FAULT_BIG_YAW_CAN;
    if (!diag->small_yaw_online) gimbal_faults |= USB_NAV_AUTH_FAULT_SMALL_YAW_CAN;
    if (!diag->pitch_online) gimbal_faults |= USB_NAV_AUTH_FAULT_PITCH_CAN;
    if (diag->yaw_state != 2u || diag->pitch_state != 2u)
        gimbal_faults |= USB_NAV_AUTH_FAULT_GIMBAL_STATE;
    if (diag->hold_fault_latched) gimbal_faults |= USB_NAV_AUTH_FAULT_BIG_YAW_HOLD;
    if (!diag->hold_acquired) gimbal_faults |= USB_NAV_AUTH_FAULT_HOLD_NOT_ACQUIRED;
    if (diag->small_yaw_error_cdeg > 300 || diag->small_yaw_error_cdeg < -300)
        gimbal_faults |= USB_NAV_AUTH_FAULT_SMALL_YAW_ZERO;
    if (diag->pitch_error_cdeg > 300 || diag->pitch_error_cdeg < -300)
        gimbal_faults |= USB_NAV_AUTH_FAULT_PITCH_ZERO;
    g_usb_navigation.authorization_fault_bits = authorization_faults;
    g_usb_navigation.gimbal_diagnostic_bits = gimbal_faults;

    (void)hold_healthy;
    return remote_online && navigation_switch && remote_mode_switch == 2u &&
           !remote_pause && WheelFeedbackValid() && DynamicYawAngleValid(diag) &&
           recovery_initialized && !recovery_rearm_required && !USBNavigationLinkBlocked();
}

uint32_t NavigationAdapterRecoveryFaults(void)
{
    uint32_t faults=0u;
    (void)GimbalNavigationHoldHealthy();
    const volatile GimbalNavigationDiagnostics *d=GimbalNavigationGetDiagnostics();
    if (!WheelFeedbackValid()) faults|=NAV_FAULT_WHEELS;
    if (!d->big_yaw_online) faults|=NAV_FAULT_BIG_YAW;
    if (!d->small_yaw_online) faults|=NAV_FAULT_SMALL_YAW;
    if (!d->pitch_online) faults|=NAV_FAULT_PITCH;
    if (!d->big_yaw_angle_valid) faults|=NAV_FAULT_REFERENCE;
    if (!d->imu_valid) faults|=NAV_FAULT_IMU;
    if (d->yaw_state==3u || d->pitch_state>=3u) faults|=NAV_FAULT_AXIS;
    if (d->yaw_state!=2u || d->pitch_state!=2u || d->scan_recovering ||
        d->navigation_hold_commanded)
        faults|=NAV_FAULT_GIMBAL_WAIT;
    return faults;
}

uint8_t NavigationAdapterIsRemoteSpinActive(void)
{
    return remote_spin;
}

uint8_t NavigationAdapterGetChassisFeedback(float *vx_mps, float *vy_mps,
                                     float *wz_radps, uint32_t *fault_mask)
{
    float q[4];
    for (unsigned i = 0u; i < 4u; ++i)
        q[i] = chassis_debug.wheel_actual_rpm[i] / NAV_REDUCTION_RATIO *
               (NAV_TWO_PI * NAV_WHEEL_RADIUS_M) / 60.0f;
    /* Inverse of ChassisOmniTranslation/Rotation, LF/RF/LB/RB logical order.
     * Keep USB feedback in the same +forward/+left body frame as 0x0201. */
    *vx_mps = NAV_SQRT_2 * (-q[0] - q[1] + q[2] + q[3]) / 4.0f;
    *vy_mps = NAV_SQRT_2 * ( q[0] - q[1] + q[2] - q[3]) / 4.0f;
    *wz_radps = NAV_SQRT_2 * (q[0] - q[1] - q[2] + q[3]) /
                 (4.0f * NAV_ROTATION_ARM_M);
    *fault_mask = chassis_debug.feedback_fault_mask;
    return WheelFeedbackValid();
}

void NavigationAdapterGetDynamicYawFeedback(
    NavigationDynamicYawFeedback *feedback)
{
    const volatile GimbalNavigationDiagnostics *diag = GimbalNavigationGetDiagnostics();
    const uint8_t angle_valid = DynamicYawAngleValid(diag);

    UpdateRecoveryState(HAL_GetTick(), diag);
    feedback->sample_time_ms = angle_valid ? diag->big_yaw_sample_time_ms : 0u;
    feedback->big_yaw_ecd = angle_valid ? diag->big_yaw_ecd : 0u;
    feedback->big_yaw_relative_deg = angle_valid ?
        (float)WrappedEcdDelta(diag->big_yaw_ecd, BIG_YAW_ZERO_ECD) *
            GIMBAL_DEG_PER_COUNT : 0.0f;
    feedback->big_yaw_rate_degps = angle_valid && isfinite(diag->big_yaw_rate_degps) ?
        diag->big_yaw_rate_degps : 0.0f;
    feedback->small_yaw_ecd = diag->small_yaw_online ? diag->small_yaw_ecd : 0u;
    feedback->pitch_ecd = diag->pitch_online ? diag->pitch_ecd : 0u;
    feedback->valid_bits = g_usb_navigation.dynamic_yaw_valid_bits;
    if (!isfinite(diag->big_yaw_rate_degps))
        feedback->valid_bits &= (uint16_t)~DYNAMIC_YAW_VALID_ANGULAR_RATE;
    feedback->state_epoch = dynamic_state_epoch;
}

