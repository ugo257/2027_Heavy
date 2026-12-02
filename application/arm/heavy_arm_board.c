#include "heavy_arm_config.h"
#include "heavy_arm_uart.h"
#include "heavy_link_uart.h"
#include "bsp_dwt.h"
#include "can.h"
#include "cmsis_os2.h"
#include "iwdg.h"
#include "tim.h"
#include <math.h>
#include <string.h>

enum {
    ARM_AXIS_MASK = ((1u << ARM_N) - 1u) & ~1u,
    ARM_GRIPPER_MASK = 1u << ARM_RC_GRIPPER,
    GRIPPER_TX_FLAG = 1u,
    ENABLE_TIMEOUT_MS = 100u,
    JOINT_FEEDBACK_TIMEOUT_US = 30000u,
    GRIPPER_FEEDBACK_TIMEOUT_US = 60000u,
    FEEDBACK_RECOVERY_MS = 20u,
    CONTROL_PERIOD_US = 1000u,
    MAX_REFERENCE_DT_US = 20000u
};

typedef struct {
    uint32_t cycles, period_us, execution_us, max_execution_us;
    unsigned registered_mask, calibrated_mask, fresh_mask, active_mask, mode;
    unsigned homed, fault_latched, feedback_paused_mask;
    uint8_t status[ARM_RC_MOTOR_COUNT], tx_result[ARM_RC_MOTOR_COUNT];
    uint32_t feedback_age_us[ARM_RC_MOTOR_COUNT], frames[ARM_RC_MOTOR_COUNT];
    ArmResult registration[ARM_RC_MOTOR_COUNT];
    float q[ARM_RC_MOTOR_COUNT], qd[ARM_RC_MOTOR_COUNT], q_ref[ARM_RC_MOTOR_COUNT];
    float shaft_position[ARM_RC_MOTOR_COUNT], shaft_velocity[ARM_RC_MOTOR_COUNT];
    float shaft_feedback_nm[ARM_RC_MOTOR_COUNT];
    float shaft_nm[ARM_RC_MOTOR_COUNT];
} HeavyArmDebug;

volatile HeavyArmDebug heavy_arm_debug;

volatile struct {
    uint32_t transmitted;
    bool fresh;
    uint8_t sequence, flags, yaw_status, wheel_mask, dm_mask;
    float yaw_shaft_rad;
} heavy_chassis_link_debug;

static uint32_t last_link_tx;
static uint8_t link_sequence, last_link_flags;

static void update_chassis_link(const HeavyArmInput *in, HeavyArmSelection selection, uint32_t now)
{
    heavy_link_uart_poll();
    HeavyLinkMessage status;
    heavy_chassis_link_debug.fresh = heavy_link_uart_receive(&status);
    if (heavy_chassis_link_debug.fresh) {
        heavy_chassis_link_debug.sequence = status.sequence;
        heavy_chassis_link_debug.flags = status.flags;
        heavy_chassis_link_debug.yaw_status = status.yaw_status;
        heavy_chassis_link_debug.wheel_mask = (uint8_t)status.values[2];
        heavy_chassis_link_debug.dm_mask = (uint8_t)status.values[3];
        heavy_chassis_link_debug.yaw_shaft_rad = (float)heavy_link_yaw_angle(&status) * .001f;
    }

    HeavyLinkMessage command = {.type = HEAVY_LINK_COMMAND, .sequence = link_sequence};
    if (selection != HEAVY_ARM_RC_DISABLED && selection != HEAVY_ARM_RC_LOST)
        command.flags = HEAVY_LINK_ENABLE;
    if (selection == HEAVY_ARM_RC_HOLD) {
        command.flags |= HEAVY_LINK_DRIVE;
        command.values[0] = (int16_t)(in->left_y * HEAVY_AXIS_FULL);
        command.values[1] = (int16_t)(in->left_x * HEAVY_AXIS_FULL);
        command.values[2] = (int16_t)(in->right_x * HEAVY_AXIS_FULL);
    } else if (selection == HEAVY_ARM_RC_GROUP_1) {
        command.flags |= HEAVY_LINK_YAW;
        command.values[3] = (int16_t)(in->left_x * HEAVY_AXIS_FULL);
    }
    if ((now - last_link_tx >= HEAVY_LINK_PERIOD || command.flags != last_link_flags) &&
        heavy_link_uart_send(&command)) {
        last_link_tx = now;
        last_link_flags = command.flags;
        ++link_sequence;
        ++heavy_chassis_link_debug.transmitted;
    }
}

typedef struct {
    bool paused, checking;
    uint32_t since_ms;
    uint32_t first_frame[ARM_RC_MOTOR_COUNT];
} FeedbackRecovery;

static ArmRcDm dm;
static ArmModel model;
static ArmWorkspace work;
static HeavyArmState mode;
static unsigned calibrated_mask;
static bool armed_sequence, arm_running, fault_latched, gripper_fault;
static bool gripper_started, gripper_running, gripper_has_goal, gripper_holding;
static uint32_t requested_enable_ms, gripper_enable_ms;
static FeedbackRecovery arm_feedback, gripper_feedback;
static unsigned holding_mask;
static float last_gravity[ARM_N];
static float gripper_goal;
static osThreadId_t gimbal_thread;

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
    heavy_arm_debug.q[0] = heavy_arm_debug.q_ref[0] = heavy_arm_home.fixed_j0_rad;
    heavy_arm_debug.registration[0] = ARM_NOT_CALIBRATED;
    for (unsigned i = HEAVY_ARM_FIRST_LOCAL_JOINT; i < ARM_RC_MOTOR_COUNT; ++i) {
        const HeavyArmMotorConfig *motor = &heavy_arm_motors[i];
        heavy_arm_debug.registration[i] = ARM_NOT_CALIBRATED;
        if (!motor->dm.control_id || !motor->dm.feedback_id) continue;
        ArmRcDmConfig cfg = motor->dm;
        cfg.ignore_feedback_status = 1;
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
    heavy_link_uart_init(&huart1, HEAVY_LINK_STATUS);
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
    arm_running = false;
    gripper_started = false;
    gripper_running = false;
    gripper_has_goal = false;
    gripper_holding = false;
    holding_mask = 0;
    arm_feedback = gripper_feedback = (FeedbackRecovery){0};
    memset(&mode, 0, sizeof(mode));
}

static unsigned read_feedback(HeavyArmInput *in, ArmRcDmFeedback *samples, unsigned *fresh_mask)
{
    unsigned fresh = 0, active = 0;
    in->q[0] = heavy_arm_home.fixed_j0_rad;
    in->qd[0] = 0.f;
    for (unsigned i = HEAVY_ARM_FIRST_LOCAL_JOINT; i < ARM_RC_MOTOR_COUNT; ++i) {
        ArmRcDmFeedback fb;
        if (arm_rc_dm_read(&dm, i, &fb)) continue;
        samples[i] = fb;
        const uint32_t age = now_us() - fb.received_us;
        uint32_t timeout = heavy_arm_motors[i].feedback_timeout_us;
        if (!timeout) timeout = i < ARM_N ? JOINT_FEEDBACK_TIMEOUT_US :
                                          GRIPPER_FEEDBACK_TIMEOUT_US;
        heavy_arm_debug.status[i] = fb.status_byte;
        heavy_arm_debug.feedback_age_us[i] = age;
        heavy_arm_debug.frames[i] = fb.frame_count;
        heavy_arm_debug.q[i] = fb.q;
        heavy_arm_debug.qd[i] = fb.qd;
        heavy_arm_debug.shaft_position[i] = fb.shaft_position;
        heavy_arm_debug.shaft_velocity[i] = fb.shaft_velocity;
        heavy_arm_debug.shaft_feedback_nm[i] = fb.shaft_torque;
        if (age <= timeout) fresh |= 1u << i;
        if (dm.motor[i].active) active |= 1u << i;
        if (i < ARM_N) {
            in->q[i] = fb.q;
            in->qd[i] = fb.qd;
        }
    }
    heavy_arm_debug.fresh_mask = fresh;
    heavy_arm_debug.active_mask = active;
    *fresh_mask = fresh;
    in->joint_feedback_fresh = (fresh & calibrated_mask & ARM_AXIS_MASK) == ARM_AXIS_MASK;
    in->arm_ready = (active & ARM_AXIS_MASK) == ARM_AXIS_MASK;
    in->gripper_ready = (active & fresh & (1u << ARM_RC_GRIPPER)) != 0;
    return fresh & active & calibrated_mask;
}

static void check_recovery(FeedbackRecovery *recovery, unsigned mask, unsigned ready,
                           const ArmRcDmFeedback *samples, uint32_t now)
{
    if ((ready & mask) != mask) {
        recovery->paused = true;
        recovery->checking = false;
    } else if (recovery->paused && !recovery->checking) {
        recovery->checking = true;
        recovery->since_ms = now;
        for (unsigned i = HEAVY_ARM_FIRST_LOCAL_JOINT; i < ARM_RC_MOTOR_COUNT; ++i)
            if (mask & (1u << i)) recovery->first_frame[i] = samples[i].frame_count;
    } else if (recovery->paused && now - recovery->since_ms >= FEEDBACK_RECOVERY_MS) {
        for (unsigned i = HEAVY_ARM_FIRST_LOCAL_JOINT; i < ARM_RC_MOTOR_COUNT; ++i)
            if ((mask & (1u << i)) && samples[i].frame_count == recovery->first_frame[i])
                return;
        recovery->paused = recovery->checking = false;
    }
}

static bool enable_arm(uint32_t now, const HeavyArmInput *in)
{
    const float speed_tol = heavy_arm_home.require_home ?
        heavy_arm_home.speed_tol_rad_s : .05f;
    for (unsigned i = HEAVY_ARM_FIRST_LOCAL_JOINT; i < ARM_N; ++i)
        if (fabsf(in->qd[i]) > speed_tol) return false;
    for (unsigned i = HEAVY_ARM_FIRST_LOCAL_JOINT; i < ARM_N; ++i) {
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

static float limit_shaft_torque(unsigned i, float torque)
{
    const float limit = heavy_arm_motors[i].shaft_torque_limit_nm;
    return fmaxf(-limit, fminf(limit, torque));
}

static void send_gravity_only(unsigned i, float gravity)
{
    ArmRcDmAxis *axis = &dm.motor[i];
    if (!axis->active) return;
    /* Keep sending so a motor that replies to commands can reconnect. */
    axis->last_joint_torque = gravity;
    axis->command_shaft_torque =
        limit_shaft_torque(i, axis->config.joint_per_shaft * gravity);
    axis->command_ready = 1;
}

static bool update_torque(unsigned i, float gravity)
{
    ArmRcDmAxis *motor = &dm.motor[i];
    if (!motor->active) return true;
    if (arm_rc_dm_step(&dm, i, gravity) != ARM_OK) return false;
    motor->command_shaft_torque = limit_shaft_torque(i, motor->command_shaft_torque);
    return true;
}

static void control_gripper(const HeavyArmInput *in, const HeavyArmOutput *out,
                            const ArmRcDmFeedback *feedback, bool can_start, float dt, uint32_t now)
{
    ArmRcDmAxis *gripper = &dm.motor[ARM_RC_GRIPPER];
    const bool manual = out->mode == HEAVY_ARM_HAND_GROUP_1 ||
                        out->mode == HEAVY_ARM_HAND_GROUP_2;
    if (gripper_started && !gripper_running && (!gripper->enable_requested ||
        (!gripper->active && now-gripper_enable_ms > ENABLE_TIMEOUT_MS))) {
        arm_rc_dm_disable(&dm, ARM_RC_GRIPPER);
        gripper_fault = true;
    }
    if (gripper_fault) return;
    if (!gripper_started && manual && can_start &&
        arm_rc_dm_enable(&dm, ARM_RC_GRIPPER) == ARM_OK) {
        gripper_started = true;
        gripper_has_goal = false;
        gripper_enable_ms = now;
    }
    if (!in->gripper_ready) {
        if (gripper_feedback.paused) {
            gripper_has_goal = false;
            gripper_holding = false;
            send_gravity_only(ARM_RC_GRIPPER, 0.f);
        }
        return;
    }
    if (out->mode == HEAVY_ARM_WAIT_FEEDBACK || out->mode == HEAVY_ARM_WAIT_NEUTRAL) {
        if ((!gripper_holding && arm_rc_dm_target(&dm, ARM_RC_GRIPPER, feedback->q)) ||
            !update_torque(ARM_RC_GRIPPER, 0.f))
            goto fail;
        gripper_holding = true;
        gripper_has_goal = false;
        return;
    }
    gripper_holding = false;
    if (!gripper_has_goal) {
        gripper_goal = feedback->q;
        gripper_has_goal = true;
        if (arm_rc_dm_target(&dm, ARM_RC_GRIPPER, gripper_goal)) goto fail;
    }
    if (out->gripper == HEAVY_ARM_GRIPPER_OPEN) gripper_goal = heavy_arm_gripper_open_rad;
    if (out->gripper == HEAVY_ARM_GRIPPER_CLOSE) gripper_goal = heavy_arm_gripper_close_rad;
    const float delta = gripper_goal-gripper->ref.q;
    const float limit = gripper->config.control.jog_v*dt;
    const float step = fmaxf(-limit, fminf(limit, delta));
    if (!arm_rc_dm_target(&dm, ARM_RC_GRIPPER, gripper->ref.q + step) &&
        update_torque(ARM_RC_GRIPPER, 0.f))
        return;
fail:
    arm_rc_dm_disable(&dm, ARM_RC_GRIPPER);
    gripper_fault = true;
}

void CAN2_TX_IRQHandler(void)
{
    HAL_CAN_IRQHandler(&hcan2);
}

static void wake_gripper_sender(CAN_HandleTypeDef *bus)
{
    if (bus == &hcan2) osThreadFlagsSet(gimbal_thread, GRIPPER_TX_FLAG);
}

void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *bus)
{
    wake_gripper_sender(bus);
}

void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *bus)
{
    wake_gripper_sender(bus);
}

void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *bus)
{
    wake_gripper_sender(bus);
}

static void send_commands(uint32_t tick)
{
    const uint32_t schedule_us = tick * CONTROL_PERIOD_US;
    arm_rc_dm_service_mask_at(&dm, schedule_us, ARM_AXIS_MASK);
    if (!arm_rc_dm_service_mask_at(&dm, schedule_us, ARM_GRIPPER_MASK))
        return;

    /* The three joints get first use of the mailboxes. Wait at most until the
     * next control tick for CAN2 to free a mailbox for the gripper. */
    osThreadFlagsClear(GRIPPER_TX_FLAG);
    hcan2.Instance->TSR = CAN_TSR_RQCP0 | CAN_TSR_RQCP1 | CAN_TSR_RQCP2;
    __HAL_CAN_ENABLE_IT(&hcan2, CAN_IT_TX_MAILBOX_EMPTY);
    if (osKernelGetTickCount() == tick &&
        arm_rc_dm_service_mask_at(&dm, schedule_us, ARM_GRIPPER_MASK) &&
        osThreadFlagsWait(GRIPPER_TX_FLAG, osFlagsWaitAny, 1u) == GRIPPER_TX_FLAG &&
        osKernelGetTickCount() == tick)
        arm_rc_dm_service_mask_at(&dm, schedule_us, ARM_GRIPPER_MASK);
    __HAL_CAN_DISABLE_IT(&hcan2, CAN_IT_TX_MAILBOX_EMPTY);
}

static void control_cycle(float dt, uint32_t tick)
{
    const uint32_t now = HAL_GetTick();
    HeavyArmInput in = {0};
    HeavyArmOutput out = {0};
    ArmRcDmFeedback samples[ARM_RC_MOTOR_COUNT] = {0};
    heavy_arm_uart_poll();
    heavy_arm_uart_dr16(&in);
    unsigned fresh;
    const unsigned ready = read_feedback(&in, samples, &fresh);
    const HeavyArmSelection selection = heavy_arm_cmd_selection(&in);
    update_chassis_link(&in, selection, now);
    const bool both_down = selection == HEAVY_ARM_RC_DISABLED;
    const bool lost = selection == HEAVY_ARM_RC_LOST;
    if (both_down) fault_latched = gripper_fault = false;
    if (lost && armed_sequence) fault_latched = true;
    if (both_down || lost || fault_latched) goto disabled;

    if (armed_sequence && !arm_running && (ready & ARM_AXIS_MASK) == ARM_AXIS_MASK)
        arm_running = true;
    if (armed_sequence && !arm_running && now-requested_enable_ms > ENABLE_TIMEOUT_MS) {
        fault_latched = true;
        goto disabled;
    }
    const bool arm_selected = selection == HEAVY_ARM_RC_GROUP_1 ||
        selection == HEAVY_ARM_RC_GROUP_2 || selection == HEAVY_ARM_RC_HOLD;
    if (!armed_sequence && arm_selected && in.joint_feedback_fresh &&
        (!heavy_arm_home.require_home ||
         (selection == HEAVY_ARM_RC_GROUP_1 && heavy_arm_home_config_valid(&heavy_arm_home)))) {
        enable_arm(now, &in);
        if (fault_latched) goto disabled;
    }
    const bool was_paused = arm_feedback.paused;
    if (arm_running) check_recovery(&arm_feedback, ARM_AXIS_MASK, ready, samples, now);
    in.joint_feedback_paused = arm_feedback.paused;
    if (gripper_started && (ready & ARM_GRIPPER_MASK)) gripper_running = true;
    if (gripper_running)
        check_recovery(&gripper_feedback, ARM_GRIPPER_MASK, ready, samples, now);
    in.gripper_ready = in.gripper_ready && !gripper_feedback.paused;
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
        if (!arm_feedback.paused && (ready & ARM_AXIS_MASK) == ARM_AXIS_MASK)
            memcpy(last_gravity, gravity, sizeof(last_gravity));
        holding_mask &= ready;
        for (unsigned i = HEAVY_ARM_FIRST_LOCAL_JOINT; i < ARM_N; ++i) {
            ArmRcDmAxis *axis = &dm.motor[i];
            if (!axis->active) continue;
            ArmResult r;
            const unsigned bit = 1u << i;
            if (arm_feedback.paused && !(ready & bit)) {
                send_gravity_only(i, last_gravity[i]);
                continue;
            }
            if (arm_feedback.paused || was_paused) {
                r = (!arm_feedback.paused || !(holding_mask & bit)) ?
                    arm_rc_dm_target(&dm, i, in.q[i]) : ARM_OK;
                holding_mask |= bit;
            } else if (out.home_reference_valid) {
                r = arm_rc_dm_reference(&dm, i, out.q_ref[i], out.qd_ref[i]);
            } else {
                r = arm_rc_dm_jog(&dm, i, out.stick[i]*heavy_arm_stick_sign[i], dt);
            }
            if (r || !update_torque(i, gravity[i])) {
                fault_latched = true;
                goto disabled;
            }
        }
        if (!arm_feedback.paused) holding_mask = 0;
        control_gripper(&in, &out, &samples[ARM_RC_GRIPPER],
                        (fresh & calibrated_mask & ARM_GRIPPER_MASK) != 0, dt, now);
    }
    goto send;

disabled:
    disable_all();
    out.mode = HEAVY_ARM_DISABLED;
    out.home_done = false;
send:
    send_commands(tick);
    heavy_arm_debug.mode = out.mode;
    heavy_arm_debug.homed = out.home_done;
    heavy_arm_debug.fault_latched = fault_latched;
    heavy_arm_debug.feedback_paused_mask = (arm_feedback.paused ? ARM_AXIS_MASK : 0u) |
                                          (gripper_feedback.paused ? ARM_GRIPPER_MASK : 0u);
    for (unsigned i = HEAVY_ARM_FIRST_LOCAL_JOINT; i < ARM_RC_MOTOR_COUNT; ++i) {
        heavy_arm_debug.q_ref[i] = dm.motor[i].ref.q;
        heavy_arm_debug.shaft_nm[i] = dm.motor[i].command_shaft_torque;
        heavy_arm_debug.tx_result[i] = dm.motor[i].last_tx_result;
    }
}

/* CubeMX already allocates the gimbal task a 4 KiB stack. */
void _GimbalTask(void *argument)
{
    (void)argument;
    gimbal_thread = osThreadGetId();
    if (dm.motor[ARM_RC_GRIPPER].can) {
        HAL_NVIC_SetPriority(CAN2_TX_IRQn, 5, 0);
        HAL_NVIC_EnableIRQ(CAN2_TX_IRQn);
    }
    uint32_t deadline = osKernelGetTickCount();
    uint32_t last = now_us() - CONTROL_PERIOD_US;
    for (;;) {
        const uint32_t started = now_us(), period = started-last;
        last = started;
        /* Use one normal reference step after a long pause. */
        const uint32_t step_us = period > 0 && period <= MAX_REFERENCE_DT_US ?
            period : CONTROL_PERIOD_US;
        control_cycle(step_us * 1e-6f, osKernelGetTickCount());
        const uint32_t execution = now_us()-started;
        ++heavy_arm_debug.cycles;
        heavy_arm_debug.period_us = period;
        heavy_arm_debug.execution_us = execution;
        if (execution > heavy_arm_debug.max_execution_us)
            heavy_arm_debug.max_execution_us = execution;
        HAL_IWDG_Refresh(&hiwdg);
        ++deadline;
        const uint32_t tick = osKernelGetTickCount();
        if ((int32_t)(deadline - tick) > 0)
            osDelayUntil(deadline);
        else
            deadline = tick;
    }
}
