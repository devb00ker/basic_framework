#ifndef CHASSIS_MATH_H
#define CHASSIS_MATH_H

#include <math.h>
#include <stdint.h>
#include "chassis_tuning.h"

typedef struct
{
    float scale;
    float filtered_load;
    float overload_s;
    float recovery_s;
    uint8_t reducing;
} CameraSpinGovernor;

/* A negative load marks unavailable or stale yaw feedback. */
static inline float CameraSpinUpdate(CameraSpinGovernor *spin, float yaw_load, float dt)
{
    if (!isfinite(yaw_load) || yaw_load < 0.0f || !isfinite(dt) || !(dt > 0.0f && dt <= 0.020f))
    {
        *spin = (CameraSpinGovernor){0};
        return 0.0f;
    }

    if (spin->scale == 0.0f)
    {
        spin->scale = CHASSIS_CAMERA_SPIN_START_SCALE;
        spin->filtered_load = fminf(yaw_load, 3.0f);
    }

    const float blend = dt / (CHASSIS_CAMERA_SPIN_LOAD_FILTER_S + dt);
    spin->filtered_load += blend * (fminf(yaw_load, 3.0f) - spin->filtered_load);
    spin->reducing = 0u;
    if (spin->filtered_load > 1.03f)
    {
        spin->overload_s = fminf(CHASSIS_CAMERA_SPIN_OVERLOAD_S, spin->overload_s + dt);
        spin->recovery_s = 0.0f;
    }
    else
    {
        spin->overload_s = 0.0f;
        if (spin->filtered_load < CHASSIS_CAMERA_SPIN_RECOVERY_LOAD)
            spin->recovery_s = fminf(CHASSIS_CAMERA_SPIN_RECOVERY_S, spin->recovery_s + dt);
        else
            spin->recovery_s = 0.0f;
    }
    // Short startup/steering transients do not lower the nominal spin target.
    // Large instantaneous errors still trigger reduction without the dwell.
    if (yaw_load >= CHASSIS_CAMERA_SPIN_SEVERE_LOAD ||
        spin->overload_s >= CHASSIS_CAMERA_SPIN_OVERLOAD_S)
    {
        spin->reducing = 1u;
        spin->recovery_s = 0.0f;
        spin->scale = fmaxf(CHASSIS_CAMERA_SPIN_MIN_SCALE,
                            spin->scale - CHASSIS_CAMERA_SPIN_DECEL_PER_S * dt);
    }
    else if (spin->recovery_s >= CHASSIS_CAMERA_SPIN_RECOVERY_S)
        spin->scale = fminf(CHASSIS_CAMERA_SPIN_MAX_SCALE,
                            spin->scale + CHASSIS_CAMERA_SPIN_ACCEL_PER_S * dt);
    return spin->scale;
}

static inline float ChassisSpinSlew(float current, float target, int spin_enabled, float dt)
{
    const float rate = spin_enabled && fabsf(target) > fabsf(current) ?
        fminf(CHASSIS_SPIN_SLEW, CHASSIS_CAMERA_SPIN_ACCEL_SLEW) : CHASSIS_SPIN_SLEW;
    const float step = rate * dt;
    return current + fmaxf(-step, fminf(step, target - current));
}

/* Measured yaw axes both increase CCW. Their angles add even with offset pivots. */
static inline float ChassisMuzzleHeadingDeg(uint16_t big_ecd, uint16_t small_ecd,
                                          uint16_t big_align_ecd, uint16_t small_zero_ecd)
{
    int32_t counts = (int32_t)big_ecd - big_align_ecd + (int32_t)small_ecd - small_zero_ecd;
    counts %= 8192;
    if (counts >= 4096) counts -= 8192;
    if (counts < -4096) counts += 8192;
    return (float)counts * (360.0f / 8192.0f);
}

static inline int ChassisHeadingFresh(uint8_t valid, uint32_t now, uint32_t tick, uint32_t timeout)
{
    return valid && (uint32_t)(now - tick) <= timeout;
}

/* Preserve this car's tested axes/sign: forward stick is (0, negative y). */
static inline void ChassisMuzzleToBody(float x, float y, float heading_deg, float *body_x, float *body_y)
{
    const float rad = heading_deg * 0.017453292519943295f;
    const float c = cosf(rad), s = sinf(rad);
    *body_x = x * c + y * s;
    *body_y = -x * s + y * c;
}

static inline void ChassisLimitVector(float *x, float *y, float limit)
{
    float norm = hypotf(*x, *y);
    if (norm > limit)
    {
        *x *= limit / norm;
        *y *= limit / norm;
    }
}

/* Apply only after a fresh navigation command passes all authorization gates.
 * Preserve direction and exact zero, including pure rotation/timeout STOP. */
static inline void ChassisNavigationTranslation(float *x, float *y)
{
    const float speed = hypotf(*x, *y);
    if (speed > 0.0f)
    {
        const float target = fminf(CHASSIS_NAV_MAX_SPEED_MPS,
                                  fmaxf(CHASSIS_NAV_MIN_SPEED_MPS, speed));
        // Divide components first so tiny finite input cannot overflow a scale.
        *x = (*x / speed) * target;
        *y = (*y / speed) * target;
    }
}

/* Remote stick deadband is applied by the caller. Limit vector magnitude in
 * legacy units without changing its direction, neutral or pure spin. */
static inline void ChassisRemoteTranslation(float *x, float *y)
{
    const float norm=hypotf(*x,*y);
    if (norm>0.0f) {
        const float target=fminf(CHASSIS_REMOTE_MAX_INPUT,
            fmaxf(CHASSIS_REMOTE_MIN_SPEED_MPS*CHASSIS_REMOTE_UNITS_PER_MPS,norm));
        *x=(*x/norm)*target;
        *y=(*y/norm)*target;
    }
}

static inline void ChassisSlewVector(float *x, float *y, float target_x, float target_y,
                                    float accel, float decel, float dt)
{
    float dx = target_x - *x, dy = target_y - *y;
    float distance = hypotf(dx, dy);
    float rate = (hypotf(target_x, target_y) < hypotf(*x, *y) ||
                  target_x * *x + target_y * *y < 0.0f) ? decel : accel;
    float step = rate * dt;
    if (distance <= step || distance == 0.0f)
    {
        *x = target_x;
        *y = target_y;
    }
    else
    {
        *x += dx * step / distance;
        *y += dy * step / distance;
    }
}

/*
 * 本车四个45度全向轮共用的平移符号矩阵。
 * 输入采用标准车体系：forward向前为正，left向左为正；
 * 输出顺序固定为LF/RF/LB/RB，即ID1/ID2/ID4/ID3。
 * scale只负责把输入单位换成电机转子RPM或旧遥控标度，不改变方向关系。
 */
static inline void ChassisOmniTranslation(float forward, float left, float scale,
                                          float wheel[4])
{
    wheel[0] = (-forward + left) * scale;
    wheel[1] = (-forward - left) * scale;
    wheel[2] = ( forward + left) * scale;
    wheel[3] = ( forward - left) * scale;
}

/* 同一轮序下的旋转符号矩阵；arm可为每个轮子的实际力臂。 */
static inline void ChassisOmniRotation(float counter_clockwise, const float arm[4],
                                       float scale, float wheel[4])
{
    wheel[0] =  counter_clockwise * arm[0] * scale;
    wheel[1] = -counter_clockwise * arm[1] * scale;
    wheel[2] = -counter_clockwise * arm[2] * scale;
    wheel[3] =  counter_clockwise * arm[3] * scale;
}

/* 四轮同比例限幅，保留平移和旋转的混合比例。 */
static inline float ChassisScaleWheels(float wheel[4], float max_rpm)
{
    float peak = 0.0f;
    for (unsigned i = 0; i < 4; ++i)
        peak = fmaxf(peak, fabsf(wheel[i]));
    float scale = peak > max_rpm ? max_rpm / peak : 1.0f;
    for (unsigned i = 0; i < 4; ++i)
        wheel[i] *= scale;
    return scale;
}

/* 混合运动优先保留平移；旋转使用剩余轮速空间，原地旋转不降额。 */
static inline float ChassisMixWheels(const float translation[4], const float rotation[4],
                                    float max_rpm, float translation_share, float wheel[4],
                                    float *translation_scale)
{
    float peak = 0.0f, spin_peak = 0.0f;
    for (unsigned i = 0; i < 4; ++i)
    {
        peak = fmaxf(peak, fabsf(translation[i]));
        spin_peak = fmaxf(spin_peak, fabsf(rotation[i]));
    }
    /* 随旋转斜坡逐步预留空间，避免刚开启自旋就跳降平移。 */
    float cap = max_rpm - fminf(spin_peak, max_rpm * (1.0f - translation_share));
    *translation_scale = peak > cap ? cap / peak : 1.0f;
    float spin_scale = 1.0f;
    for (unsigned i = 0; i < 4; ++i)
    {
        float t = translation[i] * *translation_scale;
        if (rotation[i] > 0.001f)
            spin_scale = fminf(spin_scale, (max_rpm - t) / rotation[i]);
        else if (rotation[i] < -0.001f)
            spin_scale = fminf(spin_scale, (-max_rpm - t) / rotation[i]);
    }
    spin_scale = fmaxf(0.0f, spin_scale);
    for (unsigned i = 0; i < 4; ++i)
        wheel[i] = translation[i] * *translation_scale + rotation[i] * spin_scale;
    return spin_scale;
}

/* 输入为消除电机反向配置后的轮缘速度mm/s，顺序LF、RF、LB、RB。 */
static inline void ChassisInverse(const float wheel[4], const float arm[4],
                                  float *vx, float *vy, float *wz)
{
    *vx = (-wheel[0] + wheel[1] - wheel[2] + wheel[3]) * 0.35355339059f;
    *vy = ( wheel[0] + wheel[1] - wheel[2] - wheel[3]) * 0.35355339059f;
    *wz = (wheel[0] - wheel[1] - wheel[2] + wheel[3]) /
          (arm[0] + arm[1] + arm[2] + arm[3]);
}

#endif
