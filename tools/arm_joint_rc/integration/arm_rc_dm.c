#include "arm_rc_dm.h"
#include "bsp_dwt.h"
#include "main.h"
#include <math.h>
#include <stdbool.h>
#include <string.h>

/* Exported by the paired Heavy CAN BSP: 0=error, 1=queued, 2=busy. */
uint8_t CANTransmitTry(CANInstance *instance);

static float decode(unsigned value, unsigned max_code, float range)
{
    return ((2.f * (float)value / (float)max_code) - 1.f) * range;
}

static uint16_t encode(float value, float range, unsigned max_code)
{
    const float bounded = fmaxf(-range, fminf(range, value));
    return (uint16_t)((bounded / range + 1.f) * .5f * (float)max_code);
}

static uint32_t timestamp_us(void)
{
#ifdef FDCAN
    return HAL_GetTick() * 1000u;
#else
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    const uint32_t now = (uint32_t)DWT_GetTimeline_us();
    __set_PRIMASK(irq);
    return now;
#endif
}

static void receive(CANInstance *instance)
{
    if (instance->rx_len != 8) return;
    ArmRcDmAxis *axis = instance->id;
    const ArmRcDmConfig *cfg = &axis->config;
    ArmRcDmFeedback *fb = &axis->feedback;
    const uint8_t *b = instance->rx_buff;
    const float pos = decode((unsigned)b[1] << 8 | b[2], 65535u, cfg->p_max);
    if (!fb->frame_count) {
        fb->shaft_position = pos;
    } else if (cfg->shaft_wrap > 0.f) {
        float delta = pos - axis->last_position;
        delta -= cfg->shaft_wrap * roundf(delta / cfg->shaft_wrap);
        fb->shaft_position += delta;
    } else {
        fb->shaft_position = pos;
    }
    axis->last_position = pos;
    fb->shaft_velocity = decode((unsigned)b[3] << 4 | b[4] >> 4, 4095u, cfg->v_max);
    fb->shaft_torque = decode((unsigned)(b[4] & 0x0f) << 8 | b[5], 4095u, cfg->t_max);
    fb->q = cfg->joint_per_shaft * (fb->shaft_position - cfg->shaft_zero);
    fb->qd = cfg->joint_per_shaft * fb->shaft_velocity;
    fb->status_byte = b[0];
    fb->received_us = timestamp_us();
    ++fb->frame_count;
    if (!fb->frame_count) fb->frame_count = 1;
}

static void snapshot(const ArmRcDmAxis *axis, ArmRcDmFeedback *feedback)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    *feedback = axis->feedback;
    __set_PRIMASK(irq);
}

static ArmRcDmAxis *motor(ArmRcDm *app, unsigned index)
{
    if (!app || index >= ARM_RC_MOTOR_COUNT || !app->motor[index].can) return NULL;
    return &app->motor[index];
}

ArmResult arm_rc_dm_register(ArmRcDm *app, unsigned index, const ArmRcDmConfig *cfg)
{
    if (!app || index >= ARM_RC_MOTOR_COUNT || !cfg || !cfg->bus ||
        cfg->control_id > 0x7ff || cfg->feedback_id > 0x7ff ||
        cfg->control_id == cfg->feedback_id || !cfg->send_period_us ||
        !isfinite(cfg->p_max) || cfg->p_max <= 0.f ||
        !isfinite(cfg->v_max) || cfg->v_max <= 0.f ||
        !isfinite(cfg->t_max) || cfg->t_max <= 0.f ||
        !isfinite(cfg->joint_per_shaft) || cfg->joint_per_shaft == 0.f ||
        !isfinite(cfg->shaft_zero) || !isfinite(cfg->shaft_wrap) || cfg->shaft_wrap < 0.f ||
        arm_rc_axis_config_validate(&cfg->control))
        return ARM_BAD_INPUT;
    ArmRcDmAxis *axis = &app->motor[index];
    if (axis->can) return ARM_BUSY;
    for (unsigned i = 0; i < ARM_RC_MOTOR_COUNT; ++i) {
        const ArmRcDmAxis *other = &app->motor[i];
        if (!other->can || other->config.bus != cfg->bus) continue;
        if (cfg->control_id == other->config.control_id ||
            cfg->control_id == other->config.feedback_id ||
            cfg->feedback_id == other->config.control_id ||
            cfg->feedback_id == other->config.feedback_id)
            return ARM_BAD_INPUT;
    }
    memset(axis, 0, sizeof(*axis));
    axis->config = *cfg;
    CAN_Init_Config_s can = {
        .can_handle = cfg->bus, .tx_id = cfg->control_id, .rx_id = cfg->feedback_id,
        .can_module_callback = receive, .id = axis
    };
    axis->can = CANRegister(&can);
    return axis->can ? ARM_OK : ARM_BAD_INPUT;
}

ArmResult arm_rc_dm_read(const ArmRcDm *app, unsigned index, ArmRcDmFeedback *out)
{
    if (!app || index >= ARM_RC_MOTOR_COUNT || !app->motor[index].can || !out)
        return ARM_BAD_INPUT;
    snapshot(&app->motor[index], out);
    return out->frame_count ? ARM_OK : ARM_FEEDBACK_LOST;
}

ArmResult arm_rc_dm_enable(ArmRcDm *app, unsigned index)
{
    ArmRcDmAxis *axis = motor(app, index);
    if (!axis) return ARM_BAD_INPUT;
    if (axis->enable_requested) return ARM_BUSY;
    ArmRcDmFeedback fb;
    ArmResult r = arm_rc_dm_read(app, index, &fb);
    if (r) return r;
    if (!axis->config.ignore_feedback_status && (fb.status_byte >> 4) > 1)
        return ARM_MOTOR_FAULT;
    r = arm_rc_axis_reset(&axis->ref, fb.q);
    if (r) return r;
    axis->last_joint_torque = axis->command_shaft_torque = 0.f;
    axis->enable_requested = 1;
    axis->enable_sent = axis->active = axis->command_ready = 0;
    axis->tx_valid = 0;
    return ARM_OK;
}

ArmResult arm_rc_dm_disable(ArmRcDm *app, unsigned index)
{
    ArmRcDmAxis *axis = motor(app, index);
    if (!axis) return ARM_BAD_INPUT;
    axis->enable_requested = axis->enable_sent = axis->active = axis->command_ready = 0;
    axis->last_joint_torque = axis->command_shaft_torque = 0.f;
    axis->tx_valid = 0;
    return ARM_OK;
}

ArmResult arm_rc_dm_jog(ArmRcDm *app, unsigned index, float stick, float dt_s)
{
    ArmRcDmAxis *axis = motor(app, index);
    if (!axis) return ARM_BAD_INPUT;
    if (!axis->active) return ARM_BUSY;
    return arm_rc_axis_jog(&axis->config.control, &axis->ref, stick, dt_s);
}

ArmResult arm_rc_dm_target(ArmRcDm *app, unsigned index, float q)
{
    return arm_rc_dm_reference(app, index, q, 0.f);
}

ArmResult arm_rc_dm_reference(ArmRcDm *app, unsigned index, float q, float qd)
{
    ArmRcDmAxis *axis = motor(app, index);
    if (!axis) return ARM_BAD_INPUT;
    if (!axis->active) return ARM_BUSY;
    if (!isfinite(q) || !isfinite(qd)) return ARM_BAD_INPUT;
    axis->ref = (ArmRcAxisReference){q, qd};
    return ARM_OK;
}

ArmResult arm_rc_dm_step(ArmRcDm *app, unsigned index, float gravity)
{
    ArmRcDmAxis *axis = motor(app, index);
    if (!axis) return ARM_BAD_INPUT;
    ArmRcDmFeedback fb;
    ArmResult r = arm_rc_dm_read(app, index, &fb);
    if (r) return r;
    const unsigned status = fb.status_byte >> 4;
    const bool check_status = !axis->config.ignore_feedback_status;
    if (check_status && status > 1) return ARM_MOTOR_FAULT;
    if (!axis->active || (check_status && status != 1))
        return axis->enable_requested ? ARM_IN_PROGRESS : ARM_BUSY;
    float tau;
    r = arm_rc_axis_pd(&axis->config.control, &axis->ref, fb.q, fb.qd,
                       index < ARM_N ? gravity : 0.f, &tau);
    if (r) return r;
    const float shaft = axis->config.joint_per_shaft * tau;
    if (!isfinite(shaft)) return ARM_BAD_INPUT;
    axis->last_joint_torque = tau;
    axis->command_shaft_torque = shaft;
    axis->command_ready = 1;
    return ARM_OK;
}

ArmResult arm_rc_dm_gravity(const ArmRcDm *app, const ArmModel *model,
                           float gravity[ARM_N], ArmWorkspace *work)
{
    if (!gravity) return ARM_BAD_INPUT;
    memset(gravity, 0, ARM_N * sizeof(*gravity));
    if (!app || !model || !work) return ARM_BAD_INPUT;

    float q[ARM_N];
    for (unsigned i = 0; i < ARM_N; ++i) {
        if (!app->motor[i].can) return ARM_FEEDBACK_LOST;
        ArmRcDmFeedback fb;
        ArmResult r = arm_rc_dm_read(app, i, &fb);
        if (r) return r;
        if (!app->motor[i].config.pose_calibrated) return ARM_NOT_CALIBRATED;
        q[i] = fb.q;
    }
    float computed[ARM_N];
    ArmResult r = arm_gravity(model, q, computed, work);
    if (!r) memcpy(gravity, computed, sizeof(computed));
    return r;
}

static void pack_torque(ArmRcDmAxis *axis)
{
    const uint16_t p = 32767, v = 2047;
    const uint16_t t = encode(axis->command_shaft_torque, axis->config.t_max, 4095u);
    const uint8_t frame[8] = {
        (uint8_t)(p >> 8), (uint8_t)p, (uint8_t)(v >> 4), (uint8_t)(v << 4),
        0, 0, (uint8_t)(t >> 8), (uint8_t)t
    };
    memcpy(axis->can->tx_buff, frame, sizeof(frame));
}

void arm_rc_dm_service(ArmRcDm *app)
{
    if (app) arm_rc_dm_service_at(app, timestamp_us());
}

void arm_rc_dm_service_at(ArmRcDm *app, uint32_t now)
{
    arm_rc_dm_service_mask_at(app, now, UINT32_MAX);
}

uint32_t arm_rc_dm_service_mask_at(ArmRcDm *app, uint32_t now, uint32_t mask)
{
    if (!app) return 0;
    uint32_t busy = 0;
    for (unsigned offset = 0; offset < ARM_RC_MOTOR_COUNT; ++offset) {
        const unsigned i = (app->send_cursor + offset) % ARM_RC_MOTOR_COUNT;
        if (!(mask & (1u << i))) continue;
        ArmRcDmAxis *axis = &app->motor[i];
        if (!axis->can || (axis->tx_valid &&
            now - axis->last_tx_us < axis->config.send_period_us)) continue;

        ArmRcDmFeedback fb;
        snapshot(axis, &fb);
        const unsigned status = fb.status_byte >> 4;
        const bool check_status = !axis->config.ignore_feedback_status;
        if (check_status && axis->enable_requested &&
            (status > 1 || (axis->active && status != 1)))
            arm_rc_dm_disable(app, i);
        if (axis->enable_requested && !axis->active && axis->enable_sent &&
            fb.frame_count != axis->enable_frame && (!check_status || status == 1)) {
            /* Seed the reference from the new feedback after sending enable. */
            if (arm_rc_axis_reset(&axis->ref, fb.q) == ARM_OK)
                axis->active = 1;
        }
        const int send_enable = axis->enable_requested && !axis->active;
        if (axis->active) {
            if (!axis->command_ready) continue;
            pack_torque(axis);
        } else {
            memset(axis->can->tx_buff, 0xff, 8);
            axis->can->tx_buff[7] = send_enable ? 0xfc : 0xfd;
        }
        axis->last_tx_result = CANTransmitTry(axis->can);
        if (axis->last_tx_result == 2) busy |= 1u << i;
        if (axis->last_tx_result == 1) {
            axis->last_tx_us = now;
            axis->tx_valid = 1;
            if (send_enable && !axis->enable_sent) {
                axis->enable_frame = fb.frame_count;
                axis->enable_sent = 1;
            }
        }
    }
    app->send_cursor = (app->send_cursor + 1) % ARM_RC_MOTOR_COUNT;
    return busy;
}

