#ifndef ARM_IO_H
#define ARM_IO_H
#include "arm_core.h"
typedef struct {
    /* q=A*(phi-phi0), tau_motor=A^T*tau_joint; phi is DM OUTPUT shaft rad.
     * Do not apply the DM internal gearbox ratio for a second time. */
    float A[ARM_MASS_SIZE],phi0[ARM_N],wrap_period[ARM_N],protocol_p[ARM_N],protocol_v[ARM_N],protocol_t[ARM_N];
    uint8_t calibrated;
} ArmMotorMap;
typedef struct { float last[ARM_N],unwrapped[ARM_N]; uint8_t initialized[ARM_N]; } ArmMotorTracker;
ArmResult arm_motor_state(const ArmMotorMap *map,ArmMotorTracker *tracker,const float phi[ARM_N],const float velocity[ARM_N],ArmState *state);
ArmResult arm_motor_torque(const ArmMotorMap *map,const float joint_torque[ARM_N],float motor_torque[ARM_N]);
#endif
