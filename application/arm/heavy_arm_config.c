#include "heavy_arm_config.h"
#include "can.h"

/* The CAN IDs and MIT ranges are transcribed from docs/motor.
 * Verify CAN IDs, feedback timing and MIT ranges on each actual motor.
 * joint_per_shaft, shaft_zero, shaft_wrap, pose_calibrated and torque limits
 * are filled after measurement. T_max is the MIT encoding range. */
const HeavyArmMotorConfig heavy_arm_motors[ARM_RC_MOTOR_COUNT] = {
    [1] = {.dm = {.bus=&hcan1,.control_id=0x21,.feedback_id=0x31,.send_period_us=1000,
                  .p_max=12.566f,.v_max=20,.t_max=120,
                  .control = {.kp=92.4f,.kd=12.8f,.jog_v=.20f,.jog_a=.65f,.deadband=.05f}}},
    [2] = {.dm = {.bus=&hcan1,.control_id=0x32,.feedback_id=0x42,.send_period_us=1000,
                  .p_max=12.5f,.v_max=10,.t_max=27,
                  .control = {.kp=66.f,.kd=7.68f,.jog_v=.20f,.jog_a=.80f,.deadband=.05f}}},
    [3] = {.dm = {.bus=&hcan1,.control_id=0x36,.feedback_id=0x46,.send_period_us=1000,
                  .p_max=12.5f,.v_max=30,.t_max=7,
                  .control = {.kp=4.3f,.kd=.42f,.jog_v=.20f,.jog_a=1.f,.deadband=.05f}}},
    [4] = {.dm = {.bus=&hcan2,.control_id=0x37,.feedback_id=0x47,.send_period_us=1000,
                  .p_max=12.5f,.v_max=30,.t_max=7}},
    [5] = {.dm = {.bus=&hcan2,.control_id=0x02,.feedback_id=0x12,.send_period_us=1000,
                  .p_max=12.5f,.v_max=45,.t_max=10}},
    [6] = {.dm = {.bus=&hcan2,.control_id=0x31,.feedback_id=0x41,.send_period_us=1000,
                  .p_max=6.283f,.v_max=50,.t_max=1.5f}},
    [ARM_RC_GRIPPER] = {.dm = {.bus=&hcan2,.control_id=0x38,.feedback_id=0x48,.send_period_us=10000,
                              .p_max=12.5f,.v_max=50,.t_max=1.5f}}
};

/* Commission the joints by jogging before enabling the homing sequence. */
const HeavyArmHomeConfig heavy_arm_home = {.fixed_j0_rad = 0.f, .require_home = false};
const float heavy_arm_gripper_open_rad = 0.f;
const float heavy_arm_gripper_close_rad = 0.f;
const float heavy_arm_stick_sign[ARM_N] = {1, 1, -1, 1, 1, 1, 1};
UART_HandleTypeDef *const heavy_arm_dr16_port = &huart3;
