#include "heavy_chassis.h"

#include "arm_rc_dm.h"
#include "bsp_dwt.h"
#include "dji_motor.h"
#include "heavy_chassis_cal.h"
#include "heavy_link_uart.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>

enum {
    WHEEL_COUNT = 6,
    YAW_AXIS = SUPPORT_AXIS_COUNT,
    DM_COUNT = SUPPORT_AXIS_COUNT + 1,
    FEEDBACK_TIMEOUT_MS = 30,
    ENABLE_TIMEOUT_MS = 100,
    WHEEL_TEST_MS = 150,
    WHEEL_TEST_CURRENT = 500,
    WHEEL_TX_MS = 2,
    WHEEL_MAX_CURRENT = 2000,
    WHEEL_MAX_RPM = 1200,
};

/* Provisional harness to be checked against the physical wheel labels. */
static FDCAN_HandleTypeDef *const wheel_bus = &hfdcan1;
static FDCAN_HandleTypeDef *const dm_bus = &hfdcan2;
static const uint8_t wheel_ids[WHEEL_COUNT] = {1, 2, 3, 4, 5, 6};

typedef struct {
    uint16_t control_id, feedback_id;
    float p, v, t;
    ArmRcAxisConfig control;
    bool ignore_feedback_status;
} DmSetup;

/* Rockers L/R, legs L/R, then j0. Pure-torque MIT mode. */
static const DmSetup axis_setup[DM_COUNT] = {
    {0x31, 0x41, 12.5f,   10.f,  27.f, {12.f, 1.5f, .10f, .50f, .05f}, false},
    {0x32, 0x42, 12.5f,   10.f,  27.f, {12.f, 1.5f, .10f, .50f, .05f}, false},
    {0x30, 0x40, 12.566f, 20.f, 120.f, {20.f, 2.0f, .10f, .50f, .05f}, false},
    {0x34, 0x44, 12.566f, 20.f, 120.f, {20.f, 2.0f, .10f, .50f, .05f}, false},
    {0x33, 0x43, 12.5f,   10.f,  27.f, {39.6f, 5.44f, .05f, .65f, .05f}, true},
};

/* Configure support torque limits in shaft N.m after measuring the load.
   Zero disables that axis. j0 starts at a bench limit of 2 N.m. */
volatile float heavy_chassis_dm_limit_nm[DM_COUNT] = {0.f, 0.f, 0.f, 0.f, 2.f};

volatile struct {
    uint8_t test_wheel; /* One-based main wheel, 0 idle. One pulse per write. */
    int8_t wheel_sign[MAIN_WHEEL_COUNT]; /* Positive current rolls forward: +1, otherwise -1. */
    uint8_t save; /* CAL_SAVE_WHEELS / CAL_SAVE_SUPPORT bit mask. */
    int8_t result; /* 1 saved, -1 invalid request, -2 not disabled, -3 Flash error. */
} heavy_chassis_calibration;

volatile struct {
    bool link_fresh, drive_active;
    uint8_t sequence, command_flags, wheel_fresh, dm_fresh, dm_active, calibrated;
    float wheel_rpm[WHEEL_COUNT], target_rpm[MAIN_WHEEL_COUNT];
    int16_t wheel_current[WHEEL_COUNT];
    float dm_rad[DM_COUNT], dm_reference_rad[DM_COUNT], dm_torque_nm[DM_COUNT];
    uint8_t dm_status[DM_COUNT], dm_tx_result[DM_COUNT];
    ArmResult dm_registration[DM_COUNT];
    uint32_t status_sent;
} heavy_chassis_debug;

static ArmRcDm dm;
static DJIMotorInstance *wheels[WHEEL_COUNT];
static HeavyCalibration calibration;
static uint32_t last_status_tx, last_wheel_tx, enable_since[DM_COUNT], test_started;
static uint8_t testing_wheel;
static bool last_enabled, wheel_output_active;
static float wheel_integral[MAIN_WHEEL_COUNT];

static void init_can_motors(void)
{
    DWT_Init(SystemCoreClock / 1000000u);
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        Motor_Init_Config_s cfg = {
            .motor_type = M3508,
            .can_init_config = {.can_handle = wheel_bus, .tx_id = wheel_ids[i]},
        };
        wheels[i] = DJIMotorInit(&cfg);
        DJIMotorStop(wheels[i]);
    }
    for (unsigned i = 0; i < DM_COUNT; ++i) {
        const DmSetup *spec = &axis_setup[i];
        const ArmRcDmConfig cfg = {
            .bus = dm_bus, .control_id = spec->control_id, .feedback_id = spec->feedback_id,
            .send_period_us = 2000, .joint_per_shaft = 1.f,
            .p_max = spec->p, .v_max = spec->v, .t_max = spec->t,
            .control = spec->control, .ignore_feedback_status = spec->ignore_feedback_status,
        };
        heavy_chassis_debug.dm_registration[i] = arm_rc_dm_register(&dm, i, &cfg);
    }
}

static uint8_t read_wheels(float rpm[WHEEL_COUNT])
{
    uint8_t fresh = 0;
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const uint32_t now = HAL_GetTick();
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        rpm[i] = wheels[i]->measure.speed_aps / 6.f;
        if (wheels[i]->has_feedback && now - wheels[i]->feedback_ms <= FEEDBACK_TIMEOUT_MS)
            fresh |= 1u << i;
    }
    __set_PRIMASK(primask);
    return fresh;
}

static float stick(int16_t value)
{
    const float normalized = (float)value / HEAVY_AXIS_FULL;
    return copysignf(fmaxf(0.f, (fabsf(normalized) - .05f) / .95f), normalized);
}

static void abort_pending(FDCAN_HandleTypeDef *bus)
{
    const uint32_t pending = bus->Instance->TXBRP;
    if (pending) HAL_FDCAN_AbortTxRequest(bus, pending);
}

static void control_wheels(const HeavyLinkMessage *cmd, bool enabled, uint32_t now,
                           uint8_t fresh, const float rpm[WHEEL_COUNT])
{
    const bool drive_requested = enabled && (cmd->flags & HEAVY_LINK_DRIVE);
    const bool drive = drive_requested && (calibration.valid & CAL_SAVE_WHEELS) &&
        (fresh & 0x0fu) == 0x0fu;
    const uint8_t test_request = heavy_chassis_calibration.test_wheel;
    heavy_chassis_calibration.test_wheel = 0;
    if (!enabled || drive_requested || now - test_started >= WHEEL_TEST_MS ||
        (testing_wheel && !(fresh & (1u << (testing_wheel - 1u)))))
        testing_wheel = 0;
    if (enabled && !drive_requested && test_request > 0 && test_request <= MAIN_WHEEL_COUNT &&
        (fresh & (1u << (test_request - 1u)))) {
        testing_wheel = test_request;
        test_started = now;
    }

    const float forward = stick(cmd->values[0]), right = stick(cmd->values[1]);
    const float turn = stick(cmd->values[2]);
    /* Order LF/RF/LR/RR. Positive wheel speed convention is forward for each wheel. */
    const float mix[MAIN_WHEEL_COUNT] = {
        forward + right + turn, forward - right - turn,
        forward - right + turn, forward + right - turn,
    };
    float scale = 1.f;
    for (unsigned i = 0; i < MAIN_WHEEL_COUNT; ++i) scale = fmaxf(scale, fabsf(mix[i]));
    const bool stop_now = wheel_output_active && !drive && !testing_wheel;
    if (stop_now) abort_pending(wheel_bus);
    wheel_output_active = drive || testing_wheel;

    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        float target = 0.f, current = 0.f;
        if (i < MAIN_WHEEL_COUNT) {
            if (drive) {
                target = calibration.wheel_sign[i] * mix[i] * WHEEL_MAX_RPM / scale;
                const float error = target - rpm[i];
                const float proportional = 2.f * error;
                const float next_i = fmaxf(-600.f, fminf(600.f, wheel_integral[i] + .008f * error));
                if (fabsf(proportional + next_i) <= WHEEL_MAX_CURRENT ||
                    error * (proportional + wheel_integral[i]) < 0.f)
                    wheel_integral[i] = next_i;
                current = fmaxf(-WHEEL_MAX_CURRENT, fminf(WHEEL_MAX_CURRENT,
                                                       proportional + wheel_integral[i]));
            } else {
                wheel_integral[i] = 0.f;
                if (testing_wheel == i + 1u) current = WHEEL_TEST_CURRENT;
            }
            heavy_chassis_debug.target_rpm[i] = target;
        }
        if (enabled) DJIMotorEnable(wheels[i]);
        else DJIMotorStop(wheels[i]);
        DJIMotorSetRef(wheels[i], current);
        heavy_chassis_debug.wheel_rpm[i] = rpm[i];
        heavy_chassis_debug.wheel_current[i] = (int16_t)current;
    }
    if (stop_now || now - last_wheel_tx >= WHEEL_TX_MS) {
        DJIMotorControl();
        last_wheel_tx = now;
    }
    heavy_chassis_debug.drive_active = drive;
}

static uint8_t read_dm(ArmRcDmFeedback feedback[DM_COUNT])
{
    uint8_t fresh = 0;
    for (unsigned i = 0; i < DM_COUNT; ++i) {
        if (arm_rc_dm_read(&dm, i, &feedback[i]) == ARM_OK &&
            HAL_GetTick() * 1000u - feedback[i].received_us <= FEEDBACK_TIMEOUT_MS * 1000u)
            fresh |= 1u << i;
        heavy_chassis_debug.dm_rad[i] = feedback[i].shaft_position;
        heavy_chassis_debug.dm_status[i] = feedback[i].status_byte;
    }
    return fresh;
}

static void control_dm(const HeavyLinkMessage *cmd, bool enabled, uint32_t now,
                       uint8_t fresh)
{
    if (!enabled && last_enabled) abort_pending(dm_bus);
    for (unsigned i = 0; i < DM_COUNT; ++i) {
        ArmRcDmAxis *axis = &dm.motor[i];
        if (!axis->can) continue;
        const float limit = heavy_chassis_dm_limit_nm[i];
        const bool ready = enabled && (fresh & (1u << i)) && isfinite(limit) &&
            limit > 0.f && limit <= axis_setup[i].t &&
            (i == YAW_AXIS || (calibration.valid & CAL_SAVE_SUPPORT));
        const bool yaw_selected = i == YAW_AXIS && (cmd->flags & HEAVY_LINK_YAW);
        if (!ready || (axis->enable_requested && !axis->active &&
                       now - enable_since[i] >= ENABLE_TIMEOUT_MS)) {
            if (axis->enable_requested) arm_rc_dm_disable(&dm, i);
            continue;
        }
        if (!axis->enable_requested) {
            if ((i != YAW_AXIS || yaw_selected) && arm_rc_dm_enable(&dm, i) == ARM_OK)
                enable_since[i] = now;
            continue;
        }
        if (!axis->active) continue;

        ArmResult result;
        if (i == YAW_AXIS) {
            result = arm_rc_dm_jog(&dm, i,
                yaw_selected ? (float)cmd->values[3] / HEAVY_AXIS_FULL : 0.f, .001f);
            if (!result && fabsf(axis->ref.q) >= axis_setup[i].p)
                result = arm_rc_dm_target(&dm, i, copysignf(axis_setup[i].p, axis->ref.q));
        } else {
            const float delta = calibration.support_rad[i] - axis->ref.q;
            /* Approach independently, no dependency on the drive or j0 state. */
            const float step = axis_setup[i].control.jog_v * .001f;
            result = arm_rc_dm_target(&dm, i, axis->ref.q + fmaxf(-step, fminf(step, delta)));
        }
        if (!result) result = arm_rc_dm_step(&dm, i, 0.f);
        if (result) arm_rc_dm_disable(&dm, i);
        else axis->command_shaft_torque = fmaxf(-limit, fminf(limit, axis->command_shaft_torque));
    }
    arm_rc_dm_service_at(&dm, HAL_GetTick() * 1000u);

    uint8_t active = 0;
    for (unsigned i = 0; i < DM_COUNT; ++i) {
        const ArmRcDmAxis *axis = &dm.motor[i];
        if (axis->active) active |= 1u << i;
        heavy_chassis_debug.dm_reference_rad[i] = axis->ref.q;
        heavy_chassis_debug.dm_torque_nm[i] = axis->command_shaft_torque;
        heavy_chassis_debug.dm_tx_result[i] = axis->last_tx_result;
    }
    heavy_chassis_debug.dm_active = active;
}

static void save_calibration(bool enabled, uint8_t dm_fresh, const ArmRcDmFeedback feedback[DM_COUNT])
{
    const uint8_t request = heavy_chassis_calibration.save;
    if (!request) return;
    heavy_chassis_calibration.save = 0;
    heavy_chassis_calibration.result = -1;
    if (request & ~(CAL_SAVE_WHEELS | CAL_SAVE_SUPPORT)) return;
    if (enabled) {
        heavy_chassis_calibration.result = -2;
        return;
    }
    HeavyCalibration next = calibration;
    if (request & CAL_SAVE_WHEELS) {
        for (unsigned i = 0; i < MAIN_WHEEL_COUNT; ++i) {
            const int8_t sign = heavy_chassis_calibration.wheel_sign[i];
            if (sign != -1 && sign != 1) return;
            next.wheel_sign[i] = sign;
        }
    }
    if (request & CAL_SAVE_SUPPORT) {
        if ((dm_fresh & 0x0fu) != 0x0fu) return;
        for (unsigned i = 0; i < SUPPORT_AXIS_COUNT; ++i)
            next.support_rad[i] = feedback[i].shaft_position;
    }
    next.valid |= request;
    if (!heavy_cal_save(&next)) {
        heavy_chassis_calibration.result = -3;
        return;
    }
    calibration = next;
    heavy_chassis_calibration.result = 1;
}

static void send_status(bool link_fresh, uint8_t sequence, uint32_t now)
{
    if (now - last_status_tx < HEAVY_LINK_PERIOD) return;
    const uint8_t active = heavy_chassis_debug.dm_active;
    HeavyLinkMessage status = {
        .type = HEAVY_LINK_STATUS, .sequence = sequence,
        .flags = (link_fresh ? HEAVY_STATUS_COMMAND_FRESH : 0u) |
            ((heavy_chassis_debug.dm_fresh & (1u << YAW_AXIS)) ? HEAVY_STATUS_YAW_FRESH : 0u) |
            ((active & (1u << YAW_AXIS)) ? HEAVY_STATUS_YAW_ACTIVE : 0u) |
            ((active & 0x0fu) ? HEAVY_STATUS_SUPPORT_ACTIVE : 0u) |
            (heavy_chassis_debug.drive_active ? HEAVY_STATUS_DRIVE_ACTIVE : 0u),
        .values = {0, 0, heavy_chassis_debug.wheel_fresh, heavy_chassis_debug.dm_fresh},
        .yaw_status = heavy_chassis_debug.dm_status[YAW_AXIS],
    };
    heavy_link_set_yaw_angle(&status, (int32_t)(heavy_chassis_debug.dm_rad[YAW_AXIS] * 1000.f));
    if (heavy_link_uart_send(&status)) {
        last_status_tx = now;
        ++heavy_chassis_debug.status_sent;
    }
}

void RobotInit(void)
{
    if (heavy_cal_load(&calibration)) {
        for (unsigned i = 0; i < MAIN_WHEEL_COUNT; ++i)
            heavy_chassis_calibration.wheel_sign[i] = calibration.wheel_sign[i];
    }
    init_can_motors();
    heavy_link_uart_init(&huart1, HEAVY_LINK_COMMAND);
}

void heavy_chassis_run(void)
{
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        heavy_link_uart_poll();
        HeavyLinkMessage command;
        const bool link_fresh = heavy_link_uart_receive(&command);
        const bool enabled = link_fresh && (command.flags & HEAVY_LINK_ENABLE);
        const uint32_t now = HAL_GetTick();
        float rpm[WHEEL_COUNT];
        ArmRcDmFeedback feedback[DM_COUNT] = {0};
        heavy_chassis_debug.link_fresh = link_fresh;
        heavy_chassis_debug.command_flags = link_fresh ? command.flags : 0;
        heavy_chassis_debug.sequence = command.sequence;
        heavy_chassis_debug.wheel_fresh = read_wheels(rpm);
        heavy_chassis_debug.dm_fresh = read_dm(feedback);
        control_wheels(&command, enabled, now, heavy_chassis_debug.wheel_fresh, rpm);
        control_dm(&command, enabled, now, heavy_chassis_debug.dm_fresh);
        last_enabled = enabled;
        save_calibration(enabled, heavy_chassis_debug.dm_fresh, feedback);
        heavy_chassis_debug.calibrated = calibration.valid;
        send_status(link_fresh, command.sequence, now);
        const TickType_t tick = xTaskGetTickCount();
        if (tick - wake >= pdMS_TO_TICKS(1)) wake = tick;
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(1));
    }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t count)
{
    heavy_link_uart_rx_event(uart, count);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    heavy_link_uart_error(uart);
}
