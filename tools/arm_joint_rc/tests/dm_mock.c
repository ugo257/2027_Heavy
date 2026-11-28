#include "arm_rc_dm.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static ArmRcDm app;
static uint32_t now;
static CAN_HandleTypeDef buses[2];
static CANInstance instances[ARM_RC_MOTOR_COUNT];
static uint8_t last_frame[ARM_RC_MOTOR_COUNT][8];
static unsigned queued[ARM_RC_MOTOR_COUNT];
static unsigned mailboxes[2];
static unsigned instance_count;

CANInstance *CANRegister(CAN_Init_Config_s *cfg)
{
    assert(instance_count < ARM_RC_MOTOR_COUNT);
    CANInstance *out = &instances[instance_count++];
    out->can_handle = cfg->can_handle;
    out->tx_id = cfg->tx_id;
    out->rx_id = cfg->rx_id;
    out->can_module_callback = cfg->can_module_callback;
    out->id = cfg->id;
    return out;
}

uint64_t DWT_GetTimeline_us(void)
{
    return now;
}

uint8_t CANTransmitTry(CANInstance *can)
{
    const unsigned index = (unsigned)(can->tx_id - 1u);
    unsigned *free = &mailboxes[can->can_handle == &buses[1]];
    if (!*free) return 2;
    --*free;
    memcpy(last_frame[index], can->tx_buff, 8);
    ++queued[index];
    return 1;
}

static void receive(unsigned index, unsigned state, unsigned pos)
{
    CANInstance *can = app.motor[index].can;
    const uint8_t frame[] = {
        (uint8_t)((state << 4) | (index + 1)), (uint8_t)(pos >> 8), (uint8_t)pos,
        0x80, 0x08, 0, 25, 25
    };
    memcpy(can->rx_buff, frame, sizeof(frame));
    can->rx_len = sizeof(frame);
    can->can_module_callback(can);
}

static void service(uint32_t elapsed_us)
{
    now += elapsed_us;
    mailboxes[0] = mailboxes[1] = 3;
    arm_rc_dm_service(&app);
}

static void service_cycle(void)
{
    service(2000);
    service(100);
}

static ArmRcDmConfig config(unsigned i)
{
    ArmRcDmConfig cfg = {
        .bus = &buses[i / 4],
        .control_id = (uint16_t)(i + 1), .feedback_id = (uint16_t)(0x21 + i),
        .send_period_us = 2000, .p_max = 4.f, .v_max = 30.f, .t_max = 26.f,
        .joint_per_shaft = i == 0 ? -.5f : 1.f,
        .shaft_zero = (.5f / 65535.f) * 8.f,
        .pose_calibrated = i < ARM_N
    };
    if (i < ARM_N)
        assert(arm_rc_axis_defaults(i, &cfg.control) == ARM_OK);
    else
        cfg.control = (ArmRcAxisConfig){4.f, .2f, 0.f, 1.f, 0.f};
    return cfg;
}

static float check_mit(unsigned i)
{
    const uint8_t *b = last_frame[i];
    assert((b[3] & 15) == 0 && b[4] == 0 && b[5] == 0 && (b[6] >> 4) == 0);
    return (((b[6] & 15) << 8) | b[7]) * (52.f / 4095.f) - 26.f;
}

static void test_gimbal_send_schedule(void)
{
    memset(&app, 0, sizeof(app));
    memset(queued, 0, sizeof(queued));
    instance_count = 0;
    const uint32_t joints = ((1u << ARM_N) - 1u) & ~1u;
    const uint32_t gripper = 1u << ARM_RC_GRIPPER;
    for (unsigned i = 1; i < ARM_RC_MOTOR_COUNT; ++i) {
        ArmRcDmConfig cfg = config(i);
        cfg.send_period_us = i == ARM_RC_GRIPPER ? 10000 : 1000;
        assert(arm_rc_dm_register(&app, i, &cfg) == ARM_OK);
    }
    for (unsigned tick = 0; tick < 100; ++tick) {
        now = tick * 1000u;
        mailboxes[0] = mailboxes[1] = 3;
        assert(arm_rc_dm_service_mask_at(&app, now, joints) == 0);
        const uint32_t deferred = arm_rc_dm_service_mask_at(&app, now, gripper);
        assert(deferred == (tick % 10 ? 0 : gripper));
        if (deferred) {
            ++mailboxes[1]; /* One CAN2 transmission completes inside the tick. */
            assert(arm_rc_dm_service_mask_at(&app, now, deferred) == 0);
        }
    }
    assert(queued[0] == 0 && queued[ARM_RC_GRIPPER] == 10);
    for (unsigned i = 1; i < ARM_N; ++i) assert(queued[i] == 100);
}

static void test_status_for_diagnostics(void)
{
    memset(&app, 0, sizeof(app));
    instance_count = 0;
    for (unsigned i = 1; i <= 2; ++i) {
        ArmRcDmConfig cfg = config(i);
        cfg.ignore_feedback_status = 1;
        assert(arm_rc_dm_register(&app, i, &cfg) == ARM_OK);
        assert(arm_rc_dm_enable(&app, i) == ARM_FEEDBACK_LOST);
        receive(i, 3, 32768);
        assert(arm_rc_dm_enable(&app, i) == ARM_OK);
    }
    service(0);
    service(2000);
    assert(!app.motor[1].active && !app.motor[2].active);
    assert(last_frame[1][7] == 0xfc && last_frame[2][7] == 0xfc);
    receive(1, 3, 32768); /* Raw data[0] = 0x32. */
    receive(2, 8, 32768);
    service(2000);
    assert(app.motor[1].active && app.motor[2].active);
    assert(arm_rc_dm_target(&app, 1, .25f) == ARM_OK);
    assert(arm_rc_dm_target(&app, 2, .25f) == ARM_OK);

    static const unsigned states[] = {0, 3, 8, 15, 1};
    for (unsigned k = 0; k < sizeof(states) / sizeof(states[0]); ++k) {
        receive(1, states[k], 32768);
        ArmRcDmFeedback fb;
        assert(arm_rc_dm_read(&app, 1, &fb) == ARM_OK);
        assert((fb.status_byte >> 4) == states[k]);
        for (unsigned i = 1; i <= 2; ++i)
            assert(arm_rc_dm_step(&app, i, 0.f) == ARM_OK);
        service(2000);
        for (unsigned i = 1; i <= 2; ++i) {
            assert(app.motor[i].active && app.motor[i].enable_requested);
            assert(fabsf(check_mit(i) - app.motor[i].command_shaft_torque) < .013f);
        }
    }
    assert(arm_rc_dm_disable(&app, 1) == ARM_OK);
    service(0);
    assert(last_frame[1][7] == 0xfd && app.motor[2].active);
}

int main(void)
{
    static ArmModel model;
    static ArmWorkspace work;
    float g[ARM_N];
    arm_model_default(&model);
    ArmRcDmConfig first = config(0);
    assert(arm_rc_dm_register(&app, 0, &first) == ARM_OK);
    assert(arm_rc_dm_register(&app, 1, &first) == ARM_BAD_INPUT);
    assert(arm_rc_dm_gravity(&app, &model, g, &work) == ARM_FEEDBACK_LOST);
    for (unsigned i = 0; i < ARM_N; ++i) assert(g[i] == 0.f);
    assert(arm_rc_dm_enable(&app, 0) == ARM_FEEDBACK_LOST);
    service(0);
    assert(queued[0] == 1 && last_frame[0][7] == 0xfd);
    receive(0, 0, 32768);
    ArmRcDmFeedback fb;
    assert(arm_rc_dm_read(&app, 0, &fb) == ARM_OK && fb.frame_count == 1);
    assert(fabsf(fb.q) < 1e-6f && fb.status_byte == 1);
    assert(arm_rc_dm_enable(&app, 0) == ARM_OK);
    assert(arm_rc_dm_jog(&app, 0, 1.f, .002f) == ARM_BUSY);
    service(2000);
    assert(last_frame[0][7] == 0xfc);
    service(2000);
    assert(last_frame[0][7] == 0xfc && !app.motor[0].active);
    receive(0, 1, 32760);
    service(2000);
    assert(arm_rc_dm_read(&app, 0, &fb) == ARM_OK && fb.frame_count == 2);
    assert(fb.received_us == now - 2000);
    assert(app.motor[0].active && app.motor[0].ref.q == fb.q);
    assert(last_frame[0][7] == 0xfc);
    for (unsigned k = 0; k < 40; ++k) {
        assert(arm_rc_dm_jog(&app, 0, 1.f, .002f) == ARM_OK);
        assert(arm_rc_dm_step(&app, 0, 0.f) == ARM_OK);
        service(2000);
    }
    const float tau = app.motor[0].last_joint_torque;
    assert(tau > .05f && fabsf(check_mit(0) + .5f * tau) < .013f);
    assert(arm_rc_dm_reference(&app, 0, fb.q, NAN) == ARM_BAD_INPUT);
    assert(arm_rc_dm_reference(&app, 0, fb.q, .2f) == ARM_OK);
    assert(arm_rc_dm_step(&app, 0, 0.f) == ARM_OK);
    const float expected = first.control.kd * (.2f - fb.qd);
    assert(fabsf(app.motor[0].last_joint_torque - expected) < 1e-6f);
    const unsigned count = queued[0];
    mailboxes[0] = 3;
    arm_rc_dm_service_at(&app, now + 1999);
    assert(queued[0] == count);
    arm_rc_dm_service_at(&app, now + 2000);
    assert(queued[0] == count + 1 && fabsf(check_mit(0) + .5f*expected) < .013f);
    now += 2000;

    /* Register the gripper before the missing arm motors. */
    ArmRcDmConfig grip = config(ARM_RC_GRIPPER);
    assert(arm_rc_dm_register(&app, ARM_RC_GRIPPER, &grip) == ARM_OK);
    for (unsigned i = 1; i < ARM_N; ++i) {
        ArmRcDmConfig cfg = config(i);
        assert(arm_rc_dm_register(&app, i, &cfg) == ARM_OK);
    }
    service(2000);
    unsigned queued_this_tick = 0;
    for (unsigned i = 1; i < ARM_RC_MOTOR_COUNT; ++i) queued_this_tick += queued[i];
    assert(queued_this_tick == 5);
    service(100);
    for (unsigned i = 1; i < ARM_RC_MOTOR_COUNT; ++i) {
        assert(queued[i] == 1 && last_frame[i][7] == 0xfd);
        receive(i, 0, i == 1 ? 35000 : 32768);
    }
    assert(arm_rc_dm_gravity(&app, &model, g, &work) == ARM_OK && fabsf(g[1]) > .1f);
    assert(!app.motor[1].active && !app.motor[ARM_RC_GRIPPER].active);

    assert(arm_rc_dm_enable(&app, ARM_RC_GRIPPER) == ARM_OK);
    service_cycle();
    assert(last_frame[ARM_RC_GRIPPER][7] == 0xfc);
    receive(ARM_RC_GRIPPER, 1, 32768);
    service_cycle();
    assert(arm_rc_dm_target(&app, ARM_RC_GRIPPER, .25f) == ARM_OK);
    assert(arm_rc_dm_step(&app, ARM_RC_GRIPPER, NAN) == ARM_OK);
    service_cycle();
    assert(fabsf(check_mit(ARM_RC_GRIPPER) - 1.f) < .02f);

    for (unsigned i = 1; i < ARM_N; ++i)
        assert(arm_rc_dm_enable(&app, i) == ARM_OK);
    service_cycle();
    for (unsigned i = 1; i < ARM_N; ++i) {
        assert(last_frame[i][7] == 0xfc);
        receive(i, 1, i == 1 ? 35000 : 32768);
    }
    service_cycle();
    for (unsigned i = 0; i < ARM_N; ++i) {
        assert(arm_rc_dm_read(&app, i, &fb) == ARM_OK);
        assert(arm_rc_dm_target(&app, i, fb.q) == ARM_OK);
        assert(arm_rc_dm_step(&app, i, g[i]) == ARM_OK);
    }
    service_cycle();
    for (unsigned i = 0; i < ARM_N; ++i)
        assert(fabsf(check_mit(i) - app.motor[i].command_shaft_torque) < .013f);
    assert(check_mit(ARM_RC_GRIPPER) > .9f);

    receive(0, 8, 32760);
    assert(arm_rc_dm_step(&app, 0, 0.f) == ARM_MOTOR_FAULT);
    service_cycle();
    assert(!app.motor[0].active && last_frame[0][7] == 0xfd);
    assert(app.motor[ARM_RC_GRIPPER].active && check_mit(ARM_RC_GRIPPER) > .9f);
    unsigned prior = queued[ARM_RC_GRIPPER];
    assert(arm_rc_dm_disable(&app, ARM_RC_GRIPPER) == ARM_OK);
    service_cycle();
    assert(queued[ARM_RC_GRIPPER] == prior + 1 && last_frame[ARM_RC_GRIPPER][7] == 0xfd);
    test_gimbal_send_schedule();
    test_status_for_diagnostics();
    puts("PASS: feedback, MIT torque, independent disable, status diagnostics, gravity and mailbox scheduling");
    return 0;
}
