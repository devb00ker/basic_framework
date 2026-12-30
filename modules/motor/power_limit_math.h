#ifndef POWER_LIMIT_MATH_H
#define POWER_LIMIT_MATH_H
#include <math.h>
#include <stdint.h>
#include "chassis_tuning.h"

static inline int PowerDataFresh(uint32_t now, uint32_t stamp, int seen, uint32_t timeout)
{
    return seen && (uint32_t)(now - stamp) <= timeout;
}

/* 缓冲只降额，不借能量提高上限；恢复缓升，降低立即生效。 */
static inline float PowerBudget(float base, float buffer, int buffer_fresh,
                                float full_buffer, float min_ratio)
{
    if (!buffer_fresh || !isfinite(buffer) || buffer < 0.0f)
        return base;
    float fraction = fminf(1.0f, buffer / full_buffer);
    return base * (min_ratio + (1.0f - min_ratio) * fraction);
}

static inline float PowerBudgetSlew(float previous, float target, float rise_wps, float dt)
{
    return target < previous ? target : fminf(target, previous + rise_wps * dt);
}

/* Original pre-2026-12-30 navigation allocator, kept separate from RC. */
static inline float PowerLimitCurrent(float request, float a, float b, float c)
{
    float discriminant = b * b - 4.0f * a * c;
    if (!isfinite(request) || !isfinite(discriminant) || a <= 0.0f || discriminant < 0.0f)
        return 0.0f;
    if (request > 0.0f)
        return fminf(request, fmaxf(0.0f, (-b + sqrtf(discriminant)) / (2.0f * a)));
    if (request < 0.0f)
        return fmaxf(request, fminf(0.0f, (-b - sqrtf(discriminant)) / (2.0f * a)));
    return 0.0f;
}

static inline float ChassisLegacyModelPower(float current, float rpm)
{
    const float a = 1.23e-7f * current * current;
    const float b = 1.453e-7f * rpm * rpm;
    const float c = (187.0f / 3591.0f / 9.55f) * rpm * current * 0.0003662109375f;
    return a + b + c + 4.081f;
}

static inline float ChassisLegacyScaledModelPower(const float current[4], const float rpm[4],
                                                uint8_t active_mask)
{
    float total = 0.0f;
    for (unsigned i = 0; i < 4; ++i)
        if (active_mask & (1U << i))
            total += fmaxf(0.0f, ChassisLegacyModelPower(current[i], rpm[i]));
    return total;
}

static inline float ChassisLegacyLimitPower(const float request[4], const float rpm[4],
                                          uint8_t active_mask, float budget, float out[4],
                                          float *requested, float *applied)
{
    float initial_power[4] = {0};
    *requested = 0.0f;
    for (unsigned i = 0; i < 4; ++i)
    {
        out[i] = (active_mask & (1U << i)) ? request[i] : 0.0f;
        if (active_mask & (1U << i))
            initial_power[i] = ChassisLegacyModelPower(request[i], rpm[i]);
        if (initial_power[i] >= 0.0f)
            *requested += initial_power[i];
    }
    float ratio = *requested > budget ? budget / *requested : 1.0f;
    if (*requested > budget)
        for (unsigned i = 0; i < 4; ++i)
        {
            initial_power[i] *= ratio;
            if (initial_power[i] < 0.0f)
                continue;
            const float a = 1.23e-7f;
            /* Preserve the original unparenthesized POWER_COEF macro's
             * left-to-right float evaluation for identical navigation CAN. */
            const float b = 0.0003662109375f * 187.0f / 3591.0f / 9.55f * rpm[i];
            const float c = 1.453e-7f * rpm[i] * rpm[i] - initial_power[i] + 4.081f;
            out[i] = PowerLimitCurrent(out[i], a, b, c);
        }
    *applied = ChassisLegacyScaledModelPower(out, rpm, active_mask);
    return ratio;
}

/* Infantry model: rotor RPM and raw C620 current, not battery amperes.
 * Regeneration does not offset the other wheels' positive consumption. */
static inline float ChassisModelPower(float current, float rpm)
{
    return CHASSIS_POWER_CURRENT_COEF * current * current +
           CHASSIS_POWER_MECH_COEF * rpm * current +
           CHASSIS_POWER_SPEED_COEF * rpm * rpm + CHASSIS_POWER_IDLE_W;
}

static inline float ChassisScaledModelPower(const float current[4], const float rpm[4],
                                          uint8_t active_mask, float scale)
{
    float total = 0.0f;
    for (unsigned i = 0; i < 4; ++i)
        if ((active_mask & (1U << i)) && isfinite(rpm[i]))
            total += fmaxf(0.0f, ChassisModelPower(current[i] * scale, rpm[i]));
    return total;
}

/* Ported from infantry ChassisLimitPower: keep one common factor for the
 * complete bounded current request, including slow-wheel correction currents.
 * Return the current factor (not budget/requested watts). */
static inline float ChassisLimitPower(const float request[4], const float rpm[4],
                                     uint8_t active_mask, float budget, float out[4],
                                     float *requested, float *applied)
{
    for (unsigned i = 0; i < 4; ++i)
        out[i] = (active_mask & (1U << i)) && isfinite(request[i]) && isfinite(rpm[i]) ?
                 fminf(CHASSIS_WHEEL_CURRENT_LIMIT,
                       fmaxf(-CHASSIS_WHEEL_CURRENT_LIMIT, request[i])) : 0.0f;
    *requested = ChassisScaledModelPower(out, rpm, active_mask, 1.0f);
    if (!isfinite(budget) || budget < 0.0f)
        budget = 0.0f;
    float scale = 1.0f;
    if (*requested > budget)
    {
        float low = 0.0f, high = 1.0f;
        /* The positive-part quadratic sum is convex along this ray. With a
         * feasible zero-current endpoint, bisection finds the largest factor. */
        if (ChassisScaledModelPower(out, rpm, active_mask, 0.0f) <= budget)
            for (unsigned step = 0; step < 16U; ++step)
            {
                const float mid = (low + high) * 0.5f;
                if (ChassisScaledModelPower(out, rpm, active_mask, mid) <= budget)
                    low = mid;
                else
                    high = mid;
            }
        scale = low;
        for (unsigned i = 0; i < 4; ++i)
            out[i] *= scale;
    }
    /* If fixed modeled losses already exceed budget, output zero current and
     * report the actual model sum; never fake a capped power measurement. */
    *applied = ChassisScaledModelPower(out, rpm, active_mask, 1.0f);
    return scale;
}
#endif
