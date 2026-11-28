#ifndef HEAVY_ARM_CMD_H
#define HEAVY_ARM_CMD_H

#include "heavy_arm_home.h"

#include <stdbool.h>
#include <stdint.h>

#define HEAVY_ARM_DR16_SIZE 18

/* Raw DR16 switch positions. The receiver provides a validated frame. */
typedef enum {
    HEAVY_ARM_SWITCH_UP = 1,
    HEAVY_ARM_SWITCH_DOWN = 2,
    HEAVY_ARM_SWITCH_MID = 3
} HeavyArmSwitch;

typedef enum {
    HEAVY_ARM_IDLE,
    HEAVY_ARM_DISABLED,
    HEAVY_ARM_WAIT_HOME,
    HEAVY_ARM_HOMING,
    HEAVY_ARM_HAND_GROUP_1,
    HEAVY_ARM_HAND_GROUP_2,
    HEAVY_ARM_WAIT_FEEDBACK,
    HEAVY_ARM_WAIT_NEUTRAL,
    HEAVY_ARM_WAIT_READY
} HeavyArmMode;

typedef enum {
    HEAVY_ARM_GRIPPER_NONE,
    HEAVY_ARM_GRIPPER_OPEN,
    HEAVY_ARM_GRIPPER_CLOSE
} HeavyArmGripperEvent;

typedef enum {
    HEAVY_ARM_RC_LOST,
    HEAVY_ARM_RC_DISABLED,
    HEAVY_ARM_RC_OUTSIDE,
    HEAVY_ARM_RC_GROUP_1,
    HEAVY_ARM_RC_GROUP_2,
    HEAVY_ARM_RC_HOLD
} HeavyArmSelection;

typedef struct {
    /* These status flags are provided by the UART and DM integration. */
    bool rc_fresh;
    bool joint_feedback_fresh;
    bool joint_feedback_paused; /* An active arm is waiting for stable feedback. */
    bool arm_ready; /* Local joints j1 through j6 ready. */
    bool gripper_ready;
    HeavyArmSwitch left, right;
    float left_x, left_y, right_x, right_y; /* normalized DR16 channels */
    int16_t dial; /* centered raw DR16 channel */
    float q[HEAVY_ARM_JOINTS], qd[HEAVY_ARM_JOINTS];
} HeavyArmInput;

/* Decode a single validated-length DR16/DBUS receiver frame. */
bool heavy_arm_decode_dr16(const uint8_t *bytes, unsigned length, HeavyArmInput *out);
HeavyArmSelection heavy_arm_cmd_selection(const HeavyArmInput *input);

typedef struct {
    HeavyArmMode mode;
    bool disable_all;
    bool home_done;
    bool home_reference_valid;
    float stick[HEAVY_ARM_JOINTS];
    float q_ref[HEAVY_ARM_JOINTS], qd_ref[HEAVY_ARM_JOINTS];
    HeavyArmGripperEvent gripper;
} HeavyArmOutput;

/* State is owned by the caller task. Zero initialize before use. */
typedef struct {
    HeavyArmHomeState home;
    bool home_done;
    bool dial_released;
    bool wait_neutral;
    bool home_retrigger;
    bool home_trigger_released;
} HeavyArmState;

/* During homing keep cfg fixed. q and qd use the calibrated model coordinates.
 * Return false for bad arguments or invalid calibrated homing parameters. */
bool heavy_arm_cmd_step(HeavyArmState *state, const HeavyArmHomeConfig *cfg,
                         const HeavyArmInput *input, float dt_s, HeavyArmOutput *out);

#endif
