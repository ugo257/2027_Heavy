#ifndef HEAVY_ARM_HOME_H
#define HEAVY_ARM_HOME_H

#include <stdbool.h>

#define HEAVY_ARM_JOINTS 7
#define HEAVY_ARM_FIRST_LOCAL_JOINT 1

typedef struct {
    float fixed_j0_rad;
    /* Use model indices j1 through j6 for the two local waypoints and limits. */
    float extended[HEAVY_ARM_JOINTS];
    float home[HEAVY_ARM_JOINTS];
    float speed[HEAVY_ARM_JOINTS];
    float accel[HEAVY_ARM_JOINTS];
    float position_tol_rad;
    float speed_tol_rad_s;
    bool calibrated;
    bool require_home;
} HeavyArmHomeConfig;

typedef struct {
    float start[HEAVY_ARM_JOINTS];
    float elapsed_s, duration_s;
    unsigned phase;
} HeavyArmHomeState;

bool heavy_arm_home_config_valid(const HeavyArmHomeConfig *cfg);
bool heavy_arm_home_feedback_valid(const float q[HEAVY_ARM_JOINTS],
                                   const float qd[HEAVY_ARM_JOINTS]);

/* Zero-initialize state. Call while the return is authorized, from measured
 * joint state to extended then home. Keep the configuration fixed. */
bool heavy_arm_home_step(HeavyArmHomeState *state, const HeavyArmHomeConfig *cfg,
                         const float q[HEAVY_ARM_JOINTS], const float qd[HEAVY_ARM_JOINTS],
                         float dt_s, float q_ref[HEAVY_ARM_JOINTS],
                         float qd_ref[HEAVY_ARM_JOINTS], bool *done);

#endif
