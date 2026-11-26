#include "arm_rc.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void verify_axis(unsigned index, float kp, float kd, float accel)
{
    ArmRcAxisConfig cfg;
    ArmRcAxisReference ref;
    const float initial = .1f;
    const float dt = .002f;
    assert(arm_rc_axis_defaults(index, &cfg) == ARM_OK);
    assert(cfg.kp == kp && cfg.kd == kd && cfg.jog_a == accel);
    assert(cfg.jog_v == .05f && cfg.deadband == .05f);
    assert(arm_rc_axis_reset(&ref, initial) == ARM_OK);
    assert(arm_rc_axis_jog(&cfg, &ref, .02f, dt) == ARM_OK);
    assert(ref.q == initial && ref.qd == 0.f);

    for (unsigned i = 0; i < 200; ++i) {
        const float previous = ref.qd;
        assert(arm_rc_axis_jog(&cfg, &ref, 1.f, dt) == ARM_OK);
        assert(ref.qd - previous <= accel * dt + 1e-6f);
    }
    const float moving_q = ref.q;
    assert(moving_q > initial && ref.qd == cfg.jog_v);
    for (unsigned i = 0; i < 100; ++i)
        assert(arm_rc_axis_jog(&cfg, &ref, 0.f, dt) == ARM_OK);
    assert(ref.q > moving_q && ref.qd == 0.f);
    const float holding_q = ref.q;
    assert(arm_rc_axis_jog(&cfg, &ref, 0.f, dt) == ARM_OK);
    assert(ref.q == holding_q);
    for (unsigned i = 0; i < 200; ++i)
        assert(arm_rc_axis_jog(&cfg, &ref, -1.f, dt) == ARM_OK);
    assert(ref.q < holding_q && ref.qd == -cfg.jog_v);

    const float q = .15f, qd = .2f, g = 1.1f;
    float torque;
    assert(arm_rc_axis_pd(&cfg, &ref, q, qd, g, &torque) == ARM_OK);
    assert(fabsf(torque - (g + kp * (ref.q - q) + kd * (ref.qd - qd))) < 1e-6f);
    assert(arm_rc_axis_target(&ref, q) == ARM_OK && ref.q == q && ref.qd == 0.f);
    assert(arm_rc_axis_pd(&cfg, &ref, q, 0.f, g, &torque) == ARM_OK && torque == g);
    assert(arm_rc_axis_target(&ref, NAN) == ARM_BAD_INPUT && ref.q == q);
    assert(arm_rc_axis_jog(&cfg, &ref, 1.f, 0.f) == ARM_DT_ERROR);
}

int main(void)
{
    static const float kp[ARM_N] = {39.6f, 92.4f, 66.f, 1.43f, 1.584f, .506f, .143f};
    static const float kd[ARM_N] = {5.44f, 12.8f, 7.68f, .24f, .248f, .104f, .0288f};
    static const float accel[ARM_N] = {.65f, .65f, .80f, 1.f, 1.f, 1.2f, 1.5f};
    for (unsigned i = 0; i < ARM_N; ++i) verify_axis(i, kp[i], kd[i], accel[i]);
    ArmRcAxisConfig cfg;
    assert(arm_rc_axis_defaults(ARM_RC_GRIPPER, &cfg) == ARM_BAD_INPUT);
    puts("PASS: seven default gain pairs, signed jog, hold, target and gravity + PD");
    return 0;
}
