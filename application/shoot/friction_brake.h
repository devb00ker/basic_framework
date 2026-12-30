#ifndef SENTRY_FRICTION_BRAKE_H
#define SENTRY_FRICTION_BRAKE_H

#include <math.h>
#include <stdint.h>

/* Match infantry/1 normal button-release braking, in RAW C620 current units. */
#define FRICTION_BRAKE_ENABLE 1u
#define FRICTION_CURRENT_LIMIT 15000.0f
#define FRICTION_BRAKE_KP_CURRENT_PER_RPM 2.0f
#define FRICTION_BRAKE_CURRENT_LIMIT 6000.0f
#define FRICTION_BRAKE_STOP_RPM 120.0f
#define FRICTION_BRAKE_MAX_MS 700u
#define FRICTION_BRAKE_COMMAND_TIMEOUT_MS 10u
#define FRICTION_BRAKE_FEEDBACK_TIMEOUT_MS 20u

typedef struct {
    uint32_t start_tick, generation;
    uint8_t was_running, active_mask;
} FrictionBrakeControl;

static inline uint8_t FrictionBrakeStep(FrictionBrakeControl *s,uint32_t now,
    uint32_t generation,uint8_t running,uint8_t allowed,uint8_t healthy,const float rpm[2])
{
    if (!FRICTION_BRAKE_ENABLE || !healthy || !allowed) {
        *s=(FrictionBrakeControl){0};return 0u;
    }
    if (running) {
        s->was_running=1u;s->generation=generation;s->active_mask=0u;return 0u;
    }
    if (s->generation!=generation) { *s=(FrictionBrakeControl){0};return 0u; }
    if (s->was_running) {
        s->was_running=0u;s->start_tick=now;s->active_mask=3u;
    }
    if ((uint32_t)(now-s->start_tick)>=FRICTION_BRAKE_MAX_MS) s->active_mask=0u;
    for (unsigned i=0;i<2;++i)
        if (!isfinite(rpm[i]) || fabsf(rpm[i])<=FRICTION_BRAKE_STOP_RPM)
            s->active_mask&=(uint8_t)~(1u<<i);
    return s->active_mask;
}

static inline float FrictionBrakeCurrent(float rpm)
{
    if (!isfinite(rpm) || fabsf(rpm)<=FRICTION_BRAKE_STOP_RPM) return 0.0f;
    const float limit=fminf(16384.0f,fminf(FRICTION_CURRENT_LIMIT,FRICTION_BRAKE_CURRENT_LIMIT));
    if (!isfinite(limit) || limit<=0.0f) return 0.0f;
    return copysignf(fminf(limit,fabsf(rpm)*fmaxf(0.0f,FRICTION_BRAKE_KP_CURRENT_PER_RPM)),-rpm);
}
#endif
