#ifndef CHASSIS_TUNING_H
#define CHASSIS_TUNING_H

/* Sentinel第一阶段：保持旧指令比例和PID，尚不是m/s、deg/s接口。 */
#define CHASSIS_INPUT_MAX                 396000.0f /* Historical navigation validation path only; RC bypasses this cap. */
#define CHASSIS_INPUT_ACCEL               440000.0f  /* Preserve the existing remote acceleration slope. */
#define CHASSIS_INPUT_DECEL               880000.0f
#define CHASSIS_SPIN_SLEW                  79168.0f
#define CHASSIS_CAMERA_SPIN_ACCEL_SLEW     22000.0f /* Acceleration ramp only; no yaw-load speed governor. */
#define CHASSIS_WHEEL_MAX_RPM               5500.0f  /* Operator-selected cap; current mixed demand peaks near 4624.06 rpm. */
#define CHASSIS_REMOTE_WHEEL_MAX_RPM        9000.0f  /* RC full stick / pure spin maps to this wheel envelope. */
/* No separate RC body-speed ceiling. Stick gain is derived from wheel RPM
 * and actual radius; the nonzero minimum and exact neutral remain. */
#define CHASSIS_REMOTE_UNITS_PER_MPS \
    (60.0f * 19.0f * 1000.0f / 6.28318530718f)
#define CHASSIS_REMOTE_MIN_SPEED_MPS          0.2f
#define CHASSIS_NAV_MIN_SPEED_MPS             0.2f  /* Nonzero translation magnitude; zero remains STOP. */
/* Navigation keeps its prior 30*10*660-equivalent maximum; remote is independent. */
#define CHASSIS_NAV_MAX_SPEED_MPS       1.0912901f
/* Freeze the navigation 70% factor independently of RC speed changes. */
#define CHASSIS_NAV_SPIN_SCALE                0.70f
#define CHASSIS_NAV_MAX_YAW_RATE_RADPS \
    (31667.0f * CHASSIS_NAV_SPIN_SCALE * 0.01745329252f * \
     6.28318530718f * 1.41421356237f / (60.0f * 19.0f))
#ifdef CBOARD_USB_NAVIGATION
#define CHASSIS_NAV_WHEEL_MAX_RPM CHASSIS_WHEEL_MAX_RPM /* Navigation retains 5500; remote uses its separate 9000 cap. */
#endif
#define CHASSIS_STICK_DEADBAND                10
#define CHASSIS_HEADING_TIMEOUT_MS            50u
/* RC-only infantry-style current scaling, capped at 95W total.
 * Explicit 0 bypasses RC watts only; navigation keeps its original allocator. */
#ifndef CHASSIS_POWER_LIMIT_ENABLE
#define CHASSIS_POWER_LIMIT_ENABLE             1
#endif
#if CHASSIS_POWER_LIMIT_ENABLE != 0 && CHASSIS_POWER_LIMIT_ENABLE != 1
#error CHASSIS_POWER_LIMIT_ENABLE must be 0 or 1
#endif
#define CHASSIS_DEFAULT_POWER_W              40.0f /* Original navigation referee-loss fallback. */
#define CHASSIS_REMOTE_MAX_POWER_W           95.0f
#define CHASSIS_MAX_ACCEPTED_POWER_W         200.0f
/* Same rotor-RPM/raw-C620-current model as the infantry; needs vehicle calibration.
 * Reference output Kt and reference gearbox must be kept as a matched pair. */
#define CHASSIS_POWER_CURRENT_COEF          1.23e-7f
#define CHASSIS_POWER_SPEED_COEF            1.453e-7f
#define CHASSIS_POWER_IDLE_W                4.081f
#define CHASSIS_POWER_REFERENCE_OUTPUT_KT   0.3f
#define CHASSIS_POWER_REFERENCE_GEAR_RATIO  (3591.0f / 187.0f)
#define CHASSIS_POWER_MECH_COEF \
    ((20.0f / 16384.0f) * CHASSIS_POWER_REFERENCE_OUTPUT_KT / \
     CHASSIS_POWER_REFERENCE_GEAR_RATIO / 9.549296586f)
#define CHASSIS_WHEEL_CURRENT_LIMIT        15000.0f
#define CHASSIS_SPIN_TRANSLATION_SHARE         0.70f
#define CHASSIS_POWER_RISE_WPS                10.0f
#define CHASSIS_BUFFER_FULL_J                 30.0f
#define CHASSIS_BUFFER_MIN_RATIO               0.50f
#define CHASSIS_STATUS_TIMEOUT_MS             1000U
#define CHASSIS_POWER_TIMEOUT_MS               300U

#endif
