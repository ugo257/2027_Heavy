#ifndef HEAVY_ARM_CONFIG_H
#define HEAVY_ARM_CONFIG_H

#include "arm_rc_dm.h"
#include "heavy_arm_home.h"
#include "usart.h"

typedef struct {
    ArmRcDmConfig dm;
    float shaft_torque_limit_nm;
    uint32_t feedback_timeout_us;
    bool protocol_verified;
} HeavyArmMotorConfig;

extern const HeavyArmMotorConfig heavy_arm_motors[ARM_RC_MOTOR_COUNT];
extern const HeavyArmHomeConfig heavy_arm_home;
extern const float heavy_arm_gripper_open_rad, heavy_arm_gripper_close_rad;
extern const float heavy_arm_stick_sign[ARM_N];
extern UART_HandleTypeDef *const heavy_arm_dr16_port;

#endif
