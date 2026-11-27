#include "heavy_arm_config.h"
#include "heavy_arm_uart.h"
#include "bsp_dwt.h"
#include "can.h"
#include "cmsis_os2.h"
#include "iwdg.h"
#include "tim.h"
#include <math.h>
#include <string.h>

enum {
    ARM_AXIS_MASK = (1u << ARM_N)-1u,
    ENABLE_TIMEOUT_MS = 100u,
    CONTROL_PERIOD_US = 1000u,
    MAX_REFERENCE_DT_US = 20000u
};

typedef struct {
    uint32_t cycles, period_us, execution_us, max_execution_us;
    unsigned registered_mask, calibrated_mask, fresh_mask, active_mask, mode;
    unsigned homed, fault_latched;
    uint8_t status[ARM_RC_MOTOR_COUNT], tx_result[ARM_RC_MOTOR_COUNT];
    uint32_t feedback_age_us[ARM_RC_MOTOR_COUNT], frames[ARM_RC_MOTOR_COUNT];
    ArmResult registration[ARM_RC_MOTOR_COUNT];
    float q[ARM_RC_MOTOR_COUNT], qd[ARM_RC_MOTOR_COUNT], q_ref[ARM_RC_MOTOR_COUNT];
    float shaft_position[ARM_RC_MOTOR_COUNT], shaft_velocity[ARM_RC_MOTOR_COUNT];
    float shaft_feedback_nm[ARM_RC_MOTOR_COUNT];
    float shaft_nm[ARM_RC_MOTOR_COUNT];
} HeavyArmDebug;

volatile HeavyArmDebug heavy_arm_debug;

static ArmRcDm dm;
static ArmModel model;
static ArmWorkspace work;
static HeavyArmState mode;
static unsigned calibrated_mask;
static bool armed_sequence, fault_latched, gripper_fault;
static bool gripper_started, gripper_has_goal;
static uint32_t requested_enable_ms, gripper_enable_ms;
static float gripper_goal;

static uint32_t now_us(void)
{
    return (uint32_t)DWT_GetTimeline_us();
}

static bool configured(const HeavyArmMotorConfig *motor)
{
    return motor->protocol_verified && motor->dm.pose_calibrated &&
        motor->dm.control_id && motor->dm.feedback_id &&
        isfinite(motor->shaft_torque_limit_nm) && motor->shaft_torque_limit_nm > 0.f &&
        motor->shaft_torque_limit_nm <= motor->dm.t_max;
}

static void play_startup_note(uint32_t frequency_hz, float duration_s)
{
    uint32_t timer_clock_hz = HAL_RCC_GetPCLK1Freq();
    if (RCC->CFGR & RCC_CFGR_PPRE1_2) timer_clock_hz *= 2u;
    const uint32_t period = timer_clock_hz / (htim4.Init.Prescaler + 1u) / frequency_hz;

    __HAL_TIM_SET_AUTORELOAD(&htim4, period - 1u);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, period / 8u);
    htim4.Instance->EGR = TIM_EGR_UG;
    if (HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3) == HAL_OK) {
        const float edge_s = 0.012f;
        DWT_Delay(edge_s);
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, period / 3u);
        DWT_Delay(duration_s - 2.f * edge_s);
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, period / 8u);
        DWT_Delay(edge_s);
    }
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0);
    htim4.Instance->EGR = TIM_EGR_UG;
    HAL_TIM_PWM_Stop(&htim4, TIM_CHANNEL_3);
}

void RobotInit(void)
{
    const bool cold_start = __HAL_RCC_GET_FLAG(RCC_FLAG_PORRST) &&
        !(CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk);
    __HAL_RCC_CLEAR_RESET_FLAGS();

    DWT_Init(SystemCoreClock / 1000000u);
    arm_model_default(&model);
    for (unsigned i = 0; i < ARM_RC_MOTOR_COUNT; ++i) {
        const HeavyArmMotorConfig *motor = &heavy_arm_motors[i];
        heavy_arm_debug.registration[i] = ARM_NOT_CALIBRATED;
        if (!motor->dm.control_id || !motor->dm.feedback_id) continue;
        ArmRcDmConfig cfg = motor->dm;
        bool calibrated = configured(motor);
        if (i < ARM_N && cfg.control.jog_v == 0.f) arm_rc_axis_defaults(i, &cfg.control);
        if (i == ARM_RC_GRIPPER && (!isfinite(heavy_arm_gripper_open_rad) ||
            !isfinite(heavy_arm_gripper_close_rad) ||
            heavy_arm_gripper_open_rad == heavy_arm_gripper_close_rad ||
            cfg.control.jog_v <= 0.f || cfg.control.kp <= 0.f))
            calibrated = false;
        if (!calibrated) {
            /* Feedback-only slot. Keep measured shaft values available before
             * the external transmission and zero have been measured. */
            cfg.pose_calibrated = 0;
            cfg.joint_per_shaft = 1.f;
            cfg.shaft_zero = cfg.shaft_wrap = 0.f;
            if (i == ARM_RC_GRIPPER) arm_rc_axis_defaults(6, &cfg.control);
        }
        const ArmResult r = arm_rc_dm_register(&dm, i, &cfg);
        heavy_arm_debug.registration[i] = r;
        if (!r) {
            heavy_arm_debug.registered_mask |= 1u << i;
            if (calibrated) calibrated_mask |= 1u << i;
        }
    }
    heavy_arm_debug.calibrated_mask = calibrated_mask;
    heavy_arm_uart_init(heavy_arm_dr16_port);
    __HAL_DBGMCU_FREEZE_IWDG();
    HAL_IWDG_Refresh(&hiwdg);
    if (cold_start) {
        play_startup_note(392, 0.115f);
        DWT_Delay(0.095f);
        HAL_IWDG_Refresh(&hiwdg);
        play_startup_note(523, 0.160f);
    } else {
        play_startup_note(659, 0.105f);
        DWT_Delay(0.095f);
        HAL_IWDG_Refresh(&hiwdg);
        play_startup_note(523, 0.110f);
        DWT_Delay(0.095f);
        HAL_IWDG_Refresh(&hiwdg);
        play_startup_note(392, 0.160f);
    }
    HAL_IWDG_Refresh(&hiwdg);
}

void Shoot_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *timer)
{
    (void)timer;
}

static void disable_all(void)
{
    bool pending = false;
    for (unsigned i = 0; i < ARM_RC_MOTOR_COUNT; ++i)
        pending |= dm.motor[i].enable_requested != 0;
    if (pending) {
        /* The arm owns both CAN interfaces in this firmware target. */
        const uint32_t all = CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2;
        HAL_CAN_AbortTxRequest(&hcan1, all);
        HAL_CAN_AbortTxRequest(&hcan2, all);
    }
    for (unsigned i = 0; i < ARM_RC_MOTOR_COUNT; ++i)
        if (dm.motor[i].enable_requested) arm_rc_dm_disable(&dm, i);
    armed_sequence = false;
    gripper_started = false;
    gripper_has_goal = false;
    memset(&mode, 0, sizeof(mode));
}

static unsigned read_feedback(HeavyArmInput *in)
{
    unsigned fresh = 0, active = 0;
    for (unsigned i = 0; i < ARM_RC_MOTOR_COUNT; ++i) {
        ArmRcDmFeedback fb;
        if (arm_rc_dm_read(&dm, i, &fb)) continue;
        const uint32_t age = now_us() - fb.received_us;
        uint32_t timeout = heavy_arm_motors[i].feedback_timeout_us;
        if (!timeout) timeout = i < ARM_N ? 10000u : 35000u;
        heavy_arm_debug.status[i] = fb.status_byte;
        heavy_arm_debug.feedback_age_us[i] = age;
        heavy_arm_debug.frames[i] = fb.frame_count;
        heavy_arm_debug.q[i] = fb.q;
        heavy_arm_debug.qd[i] = fb.qd;
        heavy_arm_debug.shaft_position[i] = fb.shaft_position;
        heavy_arm_debug.shaft_velocity[i] = fb.shaft_velocity;
        heavy_arm_debug.shaft_feedback_nm[i] = fb.shaft_torque;
        if (age <= timeout && (fb.status_byte >> 4) <= 1) fresh |= 1u << i;
        if (dm.motor[i].active && (fb.status_byte >> 4) == 1) active |= 1u << i;
        if (i < ARM_N) {
            in->q[i] = fb.q;
            in->qd[i] = fb.qd;
        }
    }
    heavy_arm_debug.fresh_mask = fresh;
    heavy_arm_debug.active_mask = active;
    in->joint_feedback_fresh = (fresh & calibrated_mask & ARM_AXIS_MASK) == ARM_AXIS_MASK;
    in->arm_ready = (active & ARM_AXIS_MASK) == ARM_AXIS_MASK;
    in->gripper_ready = (active & fresh & (1u << ARM_RC_GRIPPER)) != 0;
    return fresh;
}

static bool enable_arm(uint32_t now, const HeavyArmInput *in)
{
    for (unsigned i = 0; i < ARM_N; ++i)
        if (fabsf(in->qd[i]) > heavy_arm_home.speed_tol_rad_s) return false;
    for (unsigned i = 0; i < ARM_N; ++i) {
        if (arm_rc_dm_enable(&dm, i)) {
            disable_all();
            fault_latched = true;
            return false;
        }
    }
    requested_enable_ms = now;
    armed_sequence = true;
    return true;
}

static bool update_torque(unsigned i, float gravity)
{
    ArmRcDmAxis *motor = &dm.motor[i];
    if (!motor->active) return true;
    if (arm_rc_dm_step(&dm, i, gravity)) return false;
    const float limit = heavy_arm_motors[i].shaft_torque_limit_nm;
    motor->command_shaft_torque = fmaxf(-limit, fminf(limit, motor->command_shaft_torque));
    return true;
}

static void control_gripper(const HeavyArmInput *in, const HeavyArmOutput *out,
                             unsigned fresh, float dt, uint32_t now)
{
    ArmRcDmAxis *gripper = &dm.motor[ARM_RC_GRIPPER];
    const bool valid = (fresh & calibrated_mask & (1u << ARM_RC_GRIPPER)) != 0;
    const bool manual = out->mode == HEAVY_ARM_HAND_GROUP_1 ||
                        out->mode == HEAVY_ARM_HAND_GROUP_2;
    if (gripper_started && (!gripper->enable_requested || !valid ||
        (!gripper->active && now-gripper_enable_ms > ENABLE_TIMEOUT_MS))) {
        arm_rc_dm_disable(&dm, ARM_RC_GRIPPER);
        gripper_fault = true;
    }
    if (!valid || gripper_fault)
        return;
    if (!gripper->enable_requested && manual && arm_rc_dm_enable(&dm, ARM_RC_GRIPPER) == ARM_OK) {
        gripper_started = true;
        gripper_has_goal = false;
        gripper_enable_ms = now;
    }
    if (!in->gripper_ready) return;
    if (!gripper_has_goal) {
        gripper_goal = gripper->ref.q;
        gripper_has_goal = true;
    }
    if (out->gripper == HEAVY_ARM_GRIPPER_OPEN) gripper_goal = heavy_arm_gripper_open_rad;
    if (out->gripper == HEAVY_ARM_GRIPPER_CLOSE) gripper_goal = heavy_arm_gripper_close_rad;
    const float delta = gripper_goal-gripper->ref.q;
    const float limit = gripper->config.control.jog_v*dt;
    const float step = fmaxf(-limit, fminf(limit, delta));
    if (arm_rc_dm_target(&dm, ARM_RC_GRIPPER, gripper->ref.q + step) ||
        !update_torque(ARM_RC_GRIPPER, 0.f)) {
        arm_rc_dm_disable(&dm, ARM_RC_GRIPPER);
        gripper_fault = true;
    }
}

static void control_cycle(float dt, uint32_t schedule_us)
{
    const uint32_t now = HAL_GetTick();
    HeavyArmInput in = {0};
    HeavyArmOutput out = {0};
    heavy_arm_uart_poll();
    heavy_arm_uart_dr16(&in);
    const unsigned fresh = read_feedback(&in);
    const HeavyArmSelection selection = heavy_arm_cmd_selection(&in);
    const bool both_down = selection == HEAVY_ARM_RC_DISABLED;
    const bool lost = selection == HEAVY_ARM_RC_LOST;
    if (both_down) fault_latched = gripper_fault = false;
    if (lost && armed_sequence) fault_latched = true;
    if (both_down || lost || fault_latched) goto disabled;

    if (armed_sequence && (!in.joint_feedback_fresh ||
        (!in.arm_ready && now-requested_enable_ms > ENABLE_TIMEOUT_MS))) {
        fault_latched = true;
        goto disabled;
    }
    if (!armed_sequence && selection == HEAVY_ARM_RC_GROUP_1 &&
        in.joint_feedback_fresh && heavy_arm_home_config_valid(&heavy_arm_home)) {
        enable_arm(now, &in);
        if (fault_latched) goto disabled;
    }
    if (!heavy_arm_cmd_step(&mode, &heavy_arm_home, &in, dt, &out)) {
        fault_latched = true;
        goto disabled;
    }
    if (armed_sequence) {
        float gravity[ARM_N];
        if (arm_gravity(&model, in.q, gravity, &work)) {
            fault_latched = true;
            goto disabled;
        }
        for (unsigned i = 0; i < ARM_N; ++i) {
            ArmRcDmAxis *axis = &dm.motor[i];
            if (!axis->active) continue;
            ArmResult r;
            if (out.home_reference_valid) {
                r = arm_rc_dm_reference(&dm, i, out.q_ref[i], out.qd_ref[i]);
            } else {
                r = arm_rc_dm_jog(&dm, i, out.stick[i]*heavy_arm_stick_sign[i], dt);
            }
            if (r || !update_torque(i, gravity[i])) {
                fault_latched = true;
                goto disabled;
            }
        }
        control_gripper(&in, &out, fresh, dt, now);
    }
    goto send;

disabled:
    disable_all();
    out.mode = HEAVY_ARM_DISABLED;
    out.home_done = false;
send:
    arm_rc_dm_service_at(&dm, schedule_us);
    heavy_arm_debug.mode = out.mode;
    heavy_arm_debug.homed = out.home_done;
    heavy_arm_debug.fault_latched = fault_latched;
    for (unsigned i = 0; i < ARM_RC_MOTOR_COUNT; ++i) {
        heavy_arm_debug.q_ref[i] = dm.motor[i].ref.q;
        heavy_arm_debug.shaft_nm[i] = dm.motor[i].command_shaft_torque;
        heavy_arm_debug.tx_result[i] = dm.motor[i].last_tx_result;
    }
}

/* CubeMX already allocates the gimbal task a 4 KiB stack. */
void _GimbalTask(void *argument)
{
    (void)argument;
    uint32_t deadline = osKernelGetTickCount();
    uint32_t last = now_us() - CONTROL_PERIOD_US;
    for (;;) {
        const uint32_t started = now_us(), period = started-last;
        last = started;
        /* Use one normal reference step after a long pause. */
        const uint32_t step_us = period > 0 && period <= MAX_REFERENCE_DT_US ?
            period : CONTROL_PERIOD_US;
        control_cycle(step_us * 1e-6f, osKernelGetTickCount() * CONTROL_PERIOD_US);
        const uint32_t execution = now_us()-started;
        ++heavy_arm_debug.cycles;
        heavy_arm_debug.period_us = period;
        heavy_arm_debug.execution_us = execution;
        if (execution > heavy_arm_debug.max_execution_us)
            heavy_arm_debug.max_execution_us = execution;
        HAL_IWDG_Refresh(&hiwdg);
        ++deadline;
        const uint32_t tick = osKernelGetTickCount();
        if ((int32_t)(deadline-tick) <= 0) deadline = tick+1;
        osDelayUntil(deadline);
    }
}
