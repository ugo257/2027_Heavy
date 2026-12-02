#ifndef ARM_RC_DM_H
#define ARM_RC_DM_H

#include "arm_rc.h"
#include "bsp_can.h"

typedef struct {
#ifdef FDCAN
    FDCAN_HandleTypeDef *bus;
#else
    CAN_HandleTypeDef *bus;
#endif
    uint16_t control_id, feedback_id;
    uint32_t send_period_us;
    float p_max, v_max, t_max;
    float joint_per_shaft; /* signed external ratio, q = ratio * (shaft_q - shaft_zero) */
    float shaft_zero, shaft_wrap;
    uint8_t pose_calibrated; /* Used by arm_rc_dm_gravity only. */
    ArmRcAxisConfig control;
    uint8_t ignore_feedback_status; /* Preserve status_byte for diagnostics only. */
} ArmRcDmConfig;

typedef struct {
    float q, qd; /* model coordinates for arm axes; configured coordinate for gripper */
    float shaft_position, shaft_velocity, shaft_torque;
    uint32_t received_us, frame_count;
    uint8_t status_byte;
} ArmRcDmFeedback;

typedef struct {
    CANInstance *can;
    ArmRcDmConfig config;
    ArmRcAxisReference ref;
    ArmRcDmFeedback feedback;
    float last_position, last_joint_torque, command_shaft_torque;
    uint32_t last_tx_us, enable_frame;
    uint8_t tx_valid, enable_requested, enable_sent, active, command_ready, last_tx_result;
} ArmRcDmAxis;

typedef struct {
    ArmRcDmAxis motor[ARM_RC_MOTOR_COUNT];
    unsigned send_cursor;
} ArmRcDm;

/* Zero initialize, keep at a stable address, and use one owner task.
 * CAN receives asynchronously; read snapshots through arm_rc_dm_read(). */
ArmResult arm_rc_dm_register(ArmRcDm *app, unsigned index, const ArmRcDmConfig *cfg);
ArmResult arm_rc_dm_read(const ArmRcDm *app, unsigned index, ArmRcDmFeedback *out);
ArmResult arm_rc_dm_enable(ArmRcDm *app, unsigned index);
ArmResult arm_rc_dm_disable(ArmRcDm *app, unsigned index);
ArmResult arm_rc_dm_jog(ArmRcDm *app, unsigned index, float stick, float dt_s);
ArmResult arm_rc_dm_target(ArmRcDm *app, unsigned index, float q);
ArmResult arm_rc_dm_reference(ArmRcDm *app, unsigned index, float q, float qd);
/* gravity is the modeled joint torque for this axis, or zero for PD alone. */
ArmResult arm_rc_dm_step(ArmRcDm *app, unsigned index, float gravity);
/* Uses all seven calibrated feedback coordinates, whether enabled or disabled. */
ArmResult arm_rc_dm_gravity(const ArmRcDm *app, const ArmModel *model,
                           float gravity[ARM_N], ArmWorkspace *work);
/* Send requests and the latest commands at each registered motor's period. */
void arm_rc_dm_service(ArmRcDm *app);
/* For an RTOS with fixed send slots. Keep the same clock across calls. */
void arm_rc_dm_service_at(ArmRcDm *app, uint32_t schedule_us);
/* Service selected slots. Return the mask of sends deferred by full mailboxes. */
uint32_t arm_rc_dm_service_mask_at(ArmRcDm *app, uint32_t schedule_us, uint32_t mask);

#endif

