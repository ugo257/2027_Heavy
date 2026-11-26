#ifndef ARM_RC_H
#define ARM_RC_H

#include "arm_core.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ARM_RC_GRIPPER ARM_N
#define ARM_RC_MOTOR_COUNT (ARM_N + 1)

typedef struct {
    float kp, kd;
    float jog_v, jog_a, deadband;
} ArmRcAxisConfig;

typedef struct {
    float q, qd;
} ArmRcAxisReference;

/* Defaults are for the seven modeled axes. Supply gripper gains separately. */
ArmResult arm_rc_axis_defaults(unsigned axis, ArmRcAxisConfig *cfg);
ArmResult arm_rc_axis_config_validate(const ArmRcAxisConfig *cfg);

/* Start at measured position with zero reference speed. */
ArmResult arm_rc_axis_reset(ArmRcAxisReference *ref, float measured_q);
/* stick is a normalized velocity request in [-1, 1]; dt is in seconds. */
ArmResult arm_rc_axis_jog(const ArmRcAxisConfig *cfg, ArmRcAxisReference *ref,
                         float stick, float dt);
ArmResult arm_rc_axis_target(ArmRcAxisReference *ref, float q);
/* The supplied gravity term is zero for PD-only operation or for the gripper. */
ArmResult arm_rc_axis_pd(const ArmRcAxisConfig *cfg, const ArmRcAxisReference *ref,
                        float q, float qd, float gravity, float *torque);

#ifdef __cplusplus
}
#endif
#endif

