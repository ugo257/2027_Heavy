#include "heavy_arm_home.h"

#include <math.h>
#include <string.h>

enum { HOME_TO_EXTENDED = 1, HOME_TO_ZERO };

static bool pose_valid(const float pose[HEAVY_ARM_JOINTS])
{
    for (unsigned i = 0; i < HEAVY_ARM_JOINTS; ++i)
        if (!isfinite(pose[i])) return false;
    return true;
}

bool heavy_arm_home_feedback_valid(const float q[HEAVY_ARM_JOINTS],
                                   const float qd[HEAVY_ARM_JOINTS])
{
    return pose_valid(q) && pose_valid(qd);
}

bool heavy_arm_home_config_valid(const HeavyArmHomeConfig *cfg)
{
    if (!cfg || !cfg->calibrated || !isfinite(cfg->fixed_j0_rad) ||
        !isfinite(cfg->position_tol_rad) || cfg->position_tol_rad <= 0.f ||
        !isfinite(cfg->speed_tol_rad_s) || cfg->speed_tol_rad_s <= 0.f)
        return false;
    for (unsigned i = HEAVY_ARM_FIRST_LOCAL_JOINT; i < HEAVY_ARM_JOINTS; ++i)
        if (!isfinite(cfg->extended[i]) || !isfinite(cfg->home[i]) ||
            !isfinite(cfg->speed[i]) || cfg->speed[i] <= 0.f ||
            !isfinite(cfg->accel[i]) || cfg->accel[i] <= 0.f)
            return false;
    return true;
}

static bool start_segment(HeavyArmHomeState *state, const HeavyArmHomeConfig *cfg,
                          const float *from, const float *to, unsigned phase)
{
    /* Rest-to-rest quintic. Max s' = 1.875 and max |s''| = 10/sqrt(3). */
    float duration = 0.f;
    for (unsigned i = HEAVY_ARM_FIRST_LOCAL_JOINT; i < HEAVY_ARM_JOINTS; ++i) {
        const float delta = fabsf(to[i] - from[i]);
        const float speed_time = 1.875f * delta / cfg->speed[i];
        const float accel_time = sqrtf(5.773503f * delta / cfg->accel[i]);
        duration = fmaxf(duration, fmaxf(speed_time, accel_time));
    }
    if (!isfinite(duration)) return false;
    memcpy(state->start, from, sizeof(state->start));
    state->start[0] = cfg->fixed_j0_rad;
    state->duration_s = duration;
    state->elapsed_s = 0.f;
    state->phase = phase;
    return true;
}

static void sample_segment(const HeavyArmHomeState *state, const float *target,
                           float *q_ref, float *qd_ref)
{
    const float t = state->elapsed_s, T = state->duration_s;
    if (t >= T) {
        memcpy(q_ref, target, sizeof(state->start));
        q_ref[0] = state->start[0];
        memset(qd_ref, 0, sizeof(state->start));
        return;
    }
    const float u = t / T, left = 1.f - u;
    const float s = u*u*u*(10.f + u*(-15.f + 6.f*u));
    const float sd = 30.f*u*u*left*left / T;
    q_ref[0] = state->start[0];
    qd_ref[0] = 0.f;
    for (unsigned i = HEAVY_ARM_FIRST_LOCAL_JOINT; i < HEAVY_ARM_JOINTS; ++i) {
        const float delta = target[i] - state->start[i];
        q_ref[i] = state->start[i] + s*delta;
        qd_ref[i] = sd*delta;
    }
}

static bool at_pose(const HeavyArmHomeConfig *cfg, const float *q, const float *qd,
                     const float *target)
{
    for (unsigned i = HEAVY_ARM_FIRST_LOCAL_JOINT; i < HEAVY_ARM_JOINTS; ++i)
        if (fabsf(q[i] - target[i]) > cfg->position_tol_rad ||
            fabsf(qd[i]) > cfg->speed_tol_rad_s)
            return false;
    return true;
}

bool heavy_arm_home_step(HeavyArmHomeState *state, const HeavyArmHomeConfig *cfg,
                         const float q[HEAVY_ARM_JOINTS], const float qd[HEAVY_ARM_JOINTS],
                         float dt_s, float q_ref[HEAVY_ARM_JOINTS],
                         float qd_ref[HEAVY_ARM_JOINTS], bool *done)
{
    *done = false;
    if (!state->phase && !start_segment(state, cfg, q, cfg->extended, HOME_TO_EXTENDED))
        return false;
    const float *target = state->phase == HOME_TO_EXTENDED ? cfg->extended : cfg->home;
    sample_segment(state, target, q_ref, qd_ref);
    if (state->elapsed_s < state->duration_s) {
        state->elapsed_s = fminf(state->elapsed_s + dt_s, state->duration_s);
    } else if (at_pose(cfg, q, qd, target)) {
        if (state->phase == HOME_TO_EXTENDED)
            return start_segment(state, cfg, cfg->extended, cfg->home, HOME_TO_ZERO);
        *done = true;
        state->phase = 0;
    }
    return true;
}
