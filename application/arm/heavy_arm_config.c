#include "heavy_arm_config.h"
#include "can.h"

/* j0-j5 are transcribed from the DMTool screenshots in docs/motor.
 * Verify the high-nibble status using raw feedback on each actual motor.
 * joint_per_shaft, shaft_zero, shaft_wrap, pose_calibrated and torque limits
 * are filled after measurement. T_max is the MIT encoding range. */
const HeavyArmMotorConfig heavy_arm_motors[ARM_RC_MOTOR_COUNT] = {
    [0] = {.dm = {.bus=&hcan1,.control_id=0x33,.feedback_id=0x43,.send_period_us=2000,
                  .p_max=12.5f,.v_max=10,.t_max=27}},
    [1] = {.dm = {.bus=&hcan1,.control_id=0x21,.feedback_id=0x31,.send_period_us=2000,
                  .p_max=12.566f,.v_max=20,.t_max=120}},
    [2] = {.dm = {.bus=&hcan1,.control_id=0x32,.feedback_id=0x42,.send_period_us=2000,
                  .p_max=12.5f,.v_max=10,.t_max=27}},
    [3] = {.dm = {.bus=&hcan1,.control_id=0x36,.feedback_id=0x46,.send_period_us=2000,
                  .p_max=12.5f,.v_max=30,.t_max=7}},
    [4] = {.dm = {.bus=&hcan2,.control_id=0x37,.feedback_id=0x47,.send_period_us=2000,
                  .p_max=12.5f,.v_max=30,.t_max=7}},
    [5] = {.dm = {.bus=&hcan2,.control_id=0x02,.feedback_id=0x12,.send_period_us=2000,
                  .p_max=12.5f,.v_max=45,.t_max=10}},
    [6] = {.dm = {.bus=&hcan2,.send_period_us=2000}},
    [ARM_RC_GRIPPER] = {.dm = {.bus=&hcan2,.send_period_us=10000}}
};

/* Both points are recorded in the model's joint coordinates. Fill speed and
 * acceleration from the tested return path before setting calibrated. */
const HeavyArmHomeConfig heavy_arm_home = {0};
const float heavy_arm_gripper_open_rad = 0.f;
const float heavy_arm_gripper_close_rad = 0.f;
const float heavy_arm_stick_sign[ARM_N] = {1, 1, 1, 1, 1, 1, 1};
UART_HandleTypeDef *const heavy_arm_dr16_port = &huart3;
