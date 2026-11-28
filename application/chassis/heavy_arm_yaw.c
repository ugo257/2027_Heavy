#include "arm_rc_dm.h"
#include "bsp_dwt.h"
#include "can.h"
#include "cmsis_os2.h"
#include "iwdg.h"
#include "tim.h"

enum { YAW_JOINT = 0 };

static ArmRcDm yaw;

volatile struct {
    ArmResult registration;
    ArmResult feedback_result;
    ArmRcDmFeedback feedback;
    uint8_t tx_result;
} heavy_arm_yaw_debug;

void RobotInit(void)
{
    DWT_Init(SystemCoreClock / 1000000u);
    __HAL_DBGMCU_FREEZE_IWDG();
    ArmRcDmConfig config = {
        .bus = HEAVY_ARM_CHASSIS_YAW_CAN == 2 ? &hcan2 : &hcan1,
        .control_id = 0x33, .feedback_id = 0x43,
        .send_period_us = 2000,
        .p_max = 12.5f, .v_max = 10.f, .t_max = 27.f,
        .joint_per_shaft = 1.f
    };
    /* Observe the uncalibrated DM output shaft with the motor disabled. */
    arm_rc_axis_defaults(YAW_JOINT, &config.control);
    heavy_arm_yaw_debug.registration = arm_rc_dm_register(&yaw, YAW_JOINT, &config);
    HAL_IWDG_Refresh(&hiwdg);
}

void _ChassisTask(void *argument)
{
    (void)argument;
    uint32_t deadline = osKernelGetTickCount();
    for (;;) {
        arm_rc_dm_service_at(&yaw, osKernelGetTickCount() * 1000u);
        ArmRcDmFeedback feedback;
        heavy_arm_yaw_debug.feedback_result = arm_rc_dm_read(&yaw, YAW_JOINT, &feedback);
        if (heavy_arm_yaw_debug.feedback_result == ARM_OK)
            heavy_arm_yaw_debug.feedback = feedback;
        heavy_arm_yaw_debug.tx_result = yaw.motor[YAW_JOINT].last_tx_result;
        HAL_IWDG_Refresh(&hiwdg);
        ++deadline;
        const uint32_t tick = osKernelGetTickCount();
        if ((int32_t)(deadline - tick) <= 0) deadline = tick + 1;
        osDelayUntil(deadline);
    }
}

void Shoot_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *timer)
{
    (void)timer;
}
