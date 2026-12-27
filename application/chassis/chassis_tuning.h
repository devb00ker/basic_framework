#ifndef CHASSIS_TUNING_H
#define CHASSIS_TUNING_H

/* Sentinel第一阶段：保持旧指令比例和PID，尚不是m/s、deg/s接口。 */
#define CHASSIS_INPUT_MAX                 330000.0f
#define CHASSIS_INPUT_ACCEL               220000.0f  /* 约0.9s到当前手柄满杆；保留既有数值斜率 */
#define CHASSIS_INPUT_DECEL               440000.0f
#define CHASSIS_SPIN_SLEW                  39584.0f  /* 约0.8s到现有自旋目标 */
#define CHASSIS_CAMERA_SPIN_ACCEL_SLEW     11000.0f  /* About 2 s from rest to the 70% nominal command. */
#define CHASSIS_CAMERA_SPIN_MAX_SCALE         0.70f /* Hold the tested starting target; no continuous speed probing. */
#define CHASSIS_CAMERA_SPIN_START_SCALE       0.70f
#define CHASSIS_CAMERA_SPIN_MIN_SCALE         0.45f
#define CHASSIS_CAMERA_SPIN_ACCEL_PER_S       0.08f /* Recover toward the nominal target after overload clears. */
#define CHASSIS_CAMERA_SPIN_DECEL_PER_S       0.30f
#define CHASSIS_CAMERA_SPIN_LOAD_FILTER_S     0.25f
#define CHASSIS_CAMERA_SPIN_OVERLOAD_S        0.60f
#define CHASSIS_CAMERA_SPIN_RECOVERY_S        1.00f
#define CHASSIS_CAMERA_SPIN_RECOVERY_LOAD     0.98f
#define CHASSIS_CAMERA_SPIN_SEVERE_LOAD       1.50f
#define CHASSIS_WHEEL_MAX_RPM               5500.0f  /* Operator-selected cap; current mixed demand peaks near 4624.06 rpm. */
/* Remote keeps its legacy units; these limits apply to the translation vector
 * before the existing slew and muzzle-to-body transform. Zero stays zero. */
#define CHASSIS_REMOTE_MAX_INPUT          198000.0f /* 30 * 10 * 660: previous full stick increased by 50%. */
#define CHASSIS_REMOTE_UNITS_PER_MPS \
    (60.0f * 19.0f * 1000.0f / 6.28318530718f)
#define CHASSIS_REMOTE_MIN_SPEED_MPS          0.2f
#define CHASSIS_NAV_MIN_SPEED_MPS             0.2f  /* Nonzero translation magnitude; zero remains STOP. */
/* Remote full stick: 30 * 10 * 660 * 2*pi / (60 * 19 * 1000). */
#define CHASSIS_NAV_MAX_SPEED_MPS       1.0912901f
/* Remote nominal spin: 31667 * MAX_SCALE * (pi/180) * 2*pi*sqrt(2)/(60*19).
 * Match rotor RPM targets across legacy remote and navigation SI kinematics. */
#define CHASSIS_NAV_MAX_YAW_RATE_RADPS \
    (31667.0f * CHASSIS_CAMERA_SPIN_MAX_SCALE * 0.01745329252f * \
     6.28318530718f * 1.41421356237f / (60.0f * 19.0f))
#ifdef CBOARD_USB_NAVIGATION
#define CHASSIS_NAV_WHEEL_MAX_RPM CHASSIS_WHEEL_MAX_RPM /* Same rotor RPM cap as remote. */
#endif
#define CHASSIS_STICK_DEADBAND                10
#define CHASSIS_HEADING_TIMEOUT_MS            50u
#define CHASSIS_DEFAULT_POWER_W              40.0f
#define CHASSIS_MAX_ACCEPTED_POWER_W         200.0f
#define CHASSIS_SPIN_TRANSLATION_SHARE         0.70f
#define CHASSIS_POWER_RISE_WPS                10.0f
#define CHASSIS_BUFFER_FULL_J                 30.0f
#define CHASSIS_BUFFER_MIN_RATIO               0.50f
#define CHASSIS_STATUS_TIMEOUT_MS             1000U
#define CHASSIS_POWER_TIMEOUT_MS               300U

#endif
