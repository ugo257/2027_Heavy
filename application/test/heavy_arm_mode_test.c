/* Host test using simulated feedback. Excluded from firmware builds. */
#include "heavy_arm_cmd.h"
#include "heavy_arm_link.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void test_dr16(void)
{
    const uint64_t channels = 1224ull | (924ull << 11) | (364ull << 22) |
                              (1684ull << 33) | (13ull << 44);
    uint8_t wire[HEAVY_ARM_DR16_SIZE] = {0};
    for (unsigned i = 0; i < 6; ++i) wire[i] = (uint8_t)(channels >> (8*i));
    wire[16] = (uint8_t)(624u & 0xff);
    wire[17] = (uint8_t)(624u >> 8);
    HeavyArmInput input = {0};
    assert(!heavy_arm_decode_dr16(wire, sizeof(wire)-1, &input));
    assert(heavy_arm_decode_dr16(wire, sizeof(wire), &input));
    assert(input.left == HEAVY_ARM_SWITCH_MID && input.right == HEAVY_ARM_SWITCH_UP);
    assert(input.left_x == -1.f && input.left_y == 1.f && input.dial == -400);
    assert(fabsf(input.right_x - 200.f/660) < 1e-6f);
    assert(fabsf(input.right_y + 100.f/660) < 1e-6f);
    wire[5] &= 0x0f;
    assert(!heavy_arm_decode_dr16(wire, sizeof(wire), &input));
}

static void test_link(void)
{
    const uint32_t token = 0x813fe043;
    HeavyArmLinkFrame request = {HEAVY_LINK_REQUEST, HEAVY_LINK_STOP, token};
    HeavyArmLinkFrame frame;
    HeavyArmLinkParser parser = {0};
    HeavyArmPeer chassis = {0};
    uint8_t wire[HEAVY_LINK_FRAME_SIZE];
    assert(heavy_arm_peer_command(&chassis, 0) == (HEAVY_LINK_STOP | HEAVY_LINK_DISABLE));
    heavy_arm_link_encode(&request, wire);
    for (unsigned i = 0; i < 5; ++i) assert(!heavy_arm_link_byte(&parser, wire[i], &frame));
    /* A truncated frame cannot hide a subsequent good frame. */
    for (unsigned i = 0; i < sizeof(wire); ++i)
        assert(heavy_arm_link_byte(&parser, wire[i], &frame) == (i+1 == sizeof(wire)));
    heavy_arm_peer_receive(&chassis, &frame, 100);
    assert(heavy_arm_peer_command(&chassis, 100) == HEAVY_LINK_STOP);
    assert(heavy_arm_peer_reply(&chassis, 101, false, false, &frame));
    assert(!heavy_arm_link_stop_ack(&frame, token, 0));
    assert(heavy_arm_peer_reply(&chassis, 102, true, false, &frame));
    assert(heavy_arm_link_stop_ack(&frame, token, 0));
    assert(!heavy_arm_link_stop_ack(&frame, token+1, 0));
    assert(!heavy_arm_link_stop_ack(&frame, token, HEAVY_LINK_TIMEOUT_MS+1));
    assert(heavy_arm_peer_command(&chassis, 161) == (HEAVY_LINK_STOP | HEAVY_LINK_DISABLE));
    assert(!heavy_arm_peer_reply(&chassis, 161, true, false, &frame));
    heavy_arm_link_encode(&request, wire);
    wire[4] ^= 1;
    for (unsigned i = 0; i < sizeof(wire); ++i)
        assert(!heavy_arm_link_byte(&parser, wire[i], &frame));
}

static void test_manual_without_home(void)
{
    HeavyArmState state = {0};
    const HeavyArmHomeConfig cfg = {0};
    HeavyArmInput in = {
        .rc_fresh = true, .joint_feedback_fresh = true,
        .left = HEAVY_ARM_SWITCH_MID, .right = HEAVY_ARM_SWITCH_MID,
        .left_x = .1f, .left_y = .2f, .right_x = .3f, .right_y = .4f
    };
    HeavyArmOutput out;
    assert(!heavy_arm_home_config_valid(&cfg));
    assert(heavy_arm_cmd_step(&state, &cfg, &in, .001f, &out));
    assert(out.mode == HEAVY_ARM_WAIT_READY);
    in.arm_ready = true;
    assert(heavy_arm_cmd_step(&state, &cfg, &in, .001f, &out));
    assert(out.mode == HEAVY_ARM_HAND_GROUP_2 && out.stick[4] == .2f);
    assert(!out.home_reference_valid && !out.home_done);
    in.right = HEAVY_ARM_SWITCH_DOWN;
    assert(heavy_arm_cmd_step(&state, &cfg, &in, .001f, &out));
    assert(out.mode == HEAVY_ARM_IDLE && !out.disable_all);
    for (unsigned i = 0; i < HEAVY_ARM_JOINTS; ++i) assert(out.stick[i] == 0.f);
    in.right = HEAVY_ARM_SWITCH_UP;
    assert(heavy_arm_cmd_step(&state, &cfg, &in, .001f, &out));
    assert(out.mode == HEAVY_ARM_HAND_GROUP_1 && out.stick[1] == .2f);
    assert(!out.home_reference_valid && !out.home_done);
    in.right = HEAVY_ARM_SWITCH_MID;
    assert(heavy_arm_cmd_step(&state, &cfg, &in, .001f, &out));
    assert(out.mode == HEAVY_ARM_HAND_GROUP_2 && out.stick[4] == .2f);
}

int main(void)
{
    test_dr16();
    test_link();
    test_manual_without_home();
    HeavyArmState state = {0};
    HeavyArmHomeConfig cfg = {
        .fixed_j0_rad = .6f,
        .extended = {[1] = .3f, [2] = -.15f, [3] = .12f},
        .speed = {[1] = .4f, .4f, .4f, .4f, .4f, .4f},
        .accel = {[1] = 1, 1, 1, 1, 1, 1},
        .position_tol_rad = .005f,
        .speed_tol_rad_s = .02f,
        .require_home = true
    };
    HeavyArmInput in = {
        .rc_fresh = true, .left = HEAVY_ARM_SWITCH_MID, .right = HEAVY_ARM_SWITCH_UP,
        .arm_ready = true, .joint_feedback_fresh = true, .left_x = .1f, .left_y = .2f,
        .right_x = .3f, .right_y = .4f, .q = {.6f}
    };
    HeavyArmOutput out;
    assert(heavy_arm_cmd_step(&state, &cfg, &in, .001f, &out));
    assert(out.mode == HEAVY_ARM_WAIT_HOME && !out.home_reference_valid);
    cfg.calibrated = true;
    assert(heavy_arm_home_config_valid(&cfg)); /* No limits/feedback from a j0 drive. */
    in.joint_feedback_fresh = false;
    assert(heavy_arm_cmd_step(&state, &cfg, &in, .001f, &out));
    assert(out.mode == HEAVY_ARM_WAIT_READY && !out.home_reference_valid);
    in.joint_feedback_fresh = true;
    in.right = HEAVY_ARM_SWITCH_MID;
    assert(heavy_arm_cmd_step(&state, &cfg, &in, .001f, &out));
    assert(out.mode == HEAVY_ARM_WAIT_HOME && !out.home_reference_valid);
    in.right = HEAVY_ARM_SWITCH_UP;
    bool passed_extended = false;
    for (int k = 0; k < 4000 && !out.home_done; ++k) {
        assert(heavy_arm_cmd_step(&state, &cfg, &in, .001f, &out));
        assert(out.home_reference_valid && out.mode == HEAVY_ARM_HOMING);
        assert(out.q_ref[0] == cfg.fixed_j0_rad && out.qd_ref[0] == 0.f);
        if (out.q_ref[1] == cfg.extended[1]) passed_extended = true;
        for (unsigned j = HEAVY_ARM_FIRST_LOCAL_JOINT; j < HEAVY_ARM_JOINTS; ++j)
            assert(fabsf(out.qd_ref[j]) <= cfg.speed[j] + 1e-6f);
        if (k < 1600) assert(!out.home_done);
        memcpy(in.q, out.q_ref, sizeof(in.q));
        memcpy(in.qd, out.qd_ref, sizeof(in.qd));
    }
    assert(passed_extended && out.home_done && out.q_ref[1] == 0);
    assert(heavy_arm_cmd_step(&state, &cfg, &in, .001f, &out));
    assert(out.mode == HEAVY_ARM_HAND_GROUP_1 && out.stick[0] == 0.f &&
           out.stick[1] == .2f && out.stick[2] == .4f && out.stick[3] == .3f &&
           out.stick[4] == 0);
    in.right = HEAVY_ARM_SWITCH_MID;
    in.gripper_ready = true;
    assert(heavy_arm_cmd_step(&state, &cfg, &in, .001f, &out) && !out.gripper);
    in.dial = 500;
    assert(heavy_arm_cmd_step(&state, &cfg, &in, .001f, &out));
    assert(out.mode == HEAVY_ARM_HAND_GROUP_2 && out.stick[4] == .2f &&
           out.stick[5] == .1f && out.stick[6] == .3f && out.stick[0] == 0 &&
           out.gripper == HEAVY_ARM_GRIPPER_OPEN);
    assert(heavy_arm_cmd_step(&state, &cfg, &in, .001f, &out) && !out.gripper);
    in.dial = 0;
    assert(heavy_arm_cmd_step(&state, &cfg, &in, .001f, &out) && !out.gripper);
    in.dial = -500;
    assert(heavy_arm_cmd_step(&state, &cfg, &in, .001f, &out));
    assert(out.gripper == HEAVY_ARM_GRIPPER_CLOSE);

    /* A held stick must not resume motion after a brief or sustained gap. */
    in.joint_feedback_paused = true;
    in.joint_feedback_fresh = false;
    for (unsigned k = 0; k < 2000; ++k) {
        assert(heavy_arm_cmd_step(&state, &cfg, &in, .001f, &out));
        assert(out.mode == HEAVY_ARM_WAIT_FEEDBACK && out.home_done &&
               !out.home_reference_valid && !out.disable_all && !out.gripper);
    }
    in.joint_feedback_paused = false;
    in.joint_feedback_fresh = true;
    assert(heavy_arm_cmd_step(&state, &cfg, &in, .001f, &out));
    assert(out.mode == HEAVY_ARM_WAIT_NEUTRAL && out.stick[4] == 0.f);
    in.left_x = in.left_y = in.right_x = in.right_y = 0.f;
    assert(heavy_arm_cmd_step(&state, &cfg, &in, .001f, &out));
    assert(out.mode == HEAVY_ARM_WAIT_NEUTRAL);
    in.left_y = .2f;
    assert(heavy_arm_cmd_step(&state, &cfg, &in, .001f, &out));
    assert(out.mode == HEAVY_ARM_HAND_GROUP_2 && out.stick[4] == .2f && !out.gripper);
    in.dial = 0;
    assert(heavy_arm_cmd_step(&state, &cfg, &in, .001f, &out) && !out.gripper);
    in.dial = 500;
    assert(heavy_arm_cmd_step(&state, &cfg, &in, .001f, &out));
    assert(out.gripper == HEAVY_ARM_GRIPPER_OPEN);

    in.left = in.right = HEAVY_ARM_SWITCH_DOWN;
    assert(heavy_arm_cmd_step(&state, &cfg, &in, 0, &out));
    assert(out.disable_all && !out.home_done);
    in.left = HEAVY_ARM_SWITCH_MID;
    in.right = HEAVY_ARM_SWITCH_UP;
    assert(heavy_arm_cmd_step(&state, &cfg, &in, .001f, &out));
    assert(out.mode == HEAVY_ARM_HOMING && out.home_reference_valid);
    in.joint_feedback_paused = true;
    assert(heavy_arm_cmd_step(&state, &cfg, &in, .001f, &out));
    assert(out.mode == HEAVY_ARM_WAIT_FEEDBACK && !out.home_reference_valid && !out.home_done);
    in.joint_feedback_paused = false;
    in.left_y = 0.f;
    assert(heavy_arm_cmd_step(&state, &cfg, &in, .001f, &out));
    assert(out.mode == HEAVY_ARM_WAIT_NEUTRAL);
    assert(heavy_arm_cmd_step(&state, &cfg, &in, .001f, &out));
    assert(out.mode == HEAVY_ARM_WAIT_HOME && !out.home_reference_valid);
    in.right = HEAVY_ARM_SWITCH_MID;
    assert(heavy_arm_cmd_step(&state, &cfg, &in, .001f, &out));
    assert(out.mode == HEAVY_ARM_WAIT_HOME && !out.home_reference_valid);
    in.right = HEAVY_ARM_SWITCH_UP;
    in.q[1] = .1f;
    assert(heavy_arm_cmd_step(&state, &cfg, &in, .001f, &out));
    assert(out.mode == HEAVY_ARM_HOMING && out.home_reference_valid && out.q_ref[1] == in.q[1]);
    in.rc_fresh = false;
    assert(heavy_arm_cmd_step(&state, &cfg, &in, .001f, &out) && !out.home_reference_valid);
    puts("PASS: DR16, three manual positions without homing, optional homing, feedback recovery and double-down");
}
