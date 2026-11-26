#ifndef ARM_APPLICATION_H
#define ARM_APPLICATION_H
#include "arm_core.h"
#include "arm_io.h"
#include "arm_planner.h"
#include "DMmotor.h"
typedef struct {
    ArmModel model;
    ArmMotorMap mapping;
    ArmMotorTracker tracker;
    ArmController controller;
    ArmWorkspace control_work,planning_work;
    ArmPlan plans[2]; /* one immutable active plan, one staging plan */
    ArmState last_state;
    uint32_t state_time_us;
    uint32_t enable_start_us;
    DMMotorInstance *motors[ARM_N];
    uint8_t active,ready;
    ArmPlanner planner;
    uint8_t planning;
} ArmApplication;
/* Must be static/global storage, not a 4KB FreeRTOS task stack object. */
ArmResult ArmApplication_Init(ArmApplication *app,const Motor_Init_Config_s configs[ARM_N],const ArmMotorMap *calibration,const ArmModel *model);
/* Called from the application control task, not from an interrupt. */
ArmResult ArmApplication_Update(ArmApplication *app,float dt,int estop,ArmOutput *out);
/* Planning is bounded but slower than control; use a lower-priority task while
 * the 1 kHz controller continues refreshing torque. Only HOLD/SETTLED allowed.
 * Invalid targets leave the previously valid plan unchanged.
 */
ArmResult ArmApplication_Target(ArmApplication *app,const ArmPose *target,ArmPathType type);
ArmResult ArmApplication_Configuration(ArmApplication *app,const float goal[ARM_N]);
/* One lower-priority planner owner. IN_PROGRESS until commit or error. */
ArmResult ArmApplication_PlanStep(ArmApplication *app,uint16_t work_budget);
/* Low-priority checked stop; BUSY means reference moved during validation. */
ArmResult ArmApplication_Stop(ArmApplication *app);
ArmResult ArmApplication_Reset(ArmApplication *app);
#endif
