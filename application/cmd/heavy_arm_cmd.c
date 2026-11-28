#include "heavy_arm_cmd.h"

#include <math.h>

static bool switch_valid(HeavyArmSwitch sw)
{
    return sw == HEAVY_ARM_SWITCH_UP || sw == HEAVY_ARM_SWITCH_MID ||
           sw == HEAVY_ARM_SWITCH_DOWN;
}

bool heavy_arm_decode_dr16(const uint8_t *b, unsigned length, HeavyArmInput *out)
{
    if (!b || !out || length != HEAVY_ARM_DR16_SIZE) return false;
    enum { CENTER = 1024, SPAN = 660 };
    const int raw[] = {
        ((unsigned)b[0] | (unsigned)b[1] << 8) & 0x7ff,
        (((unsigned)b[1] >> 3) | (unsigned)b[2] << 5) & 0x7ff,
        (((unsigned)b[2] >> 6) | (unsigned)b[3] << 2 | (unsigned)b[4] << 10) & 0x7ff,
        (((unsigned)b[4] >> 1) | (unsigned)b[5] << 7) & 0x7ff,
        ((unsigned)b[16] | (unsigned)b[17] << 8) & 0x7ff
    };
    const HeavyArmSwitch left = (HeavyArmSwitch)((b[5] >> 6) & 3u);
    const HeavyArmSwitch right = (HeavyArmSwitch)((b[5] >> 4) & 3u);
    if (!switch_valid(left) || !switch_valid(right)) return false;
    for (unsigned i = 0; i < 5; ++i)
        if (raw[i] < CENTER-SPAN || raw[i] > CENTER+SPAN) return false;
    out->left = left;
    out->right = right;
    out->right_x = (raw[0]-CENTER)/(float)SPAN;
    out->right_y = (raw[1]-CENTER)/(float)SPAN;
    out->left_x = (raw[2]-CENTER)/(float)SPAN;
    out->left_y = (raw[3]-CENTER)/(float)SPAN;
    out->dial = raw[4]-CENTER;
    return true;
}

HeavyArmSelection heavy_arm_cmd_selection(const HeavyArmInput *input)
{
    if (!input->rc_fresh || !switch_valid(input->left) || !switch_valid(input->right))
        return HEAVY_ARM_RC_LOST;
    if (input->left == HEAVY_ARM_SWITCH_DOWN && input->right == HEAVY_ARM_SWITCH_DOWN)
        return HEAVY_ARM_RC_DISABLED;
    if (input->left != HEAVY_ARM_SWITCH_MID) return HEAVY_ARM_RC_OUTSIDE;
    if (input->right == HEAVY_ARM_SWITCH_UP) return HEAVY_ARM_RC_GROUP_1;
    if (input->right == HEAVY_ARM_SWITCH_MID) return HEAVY_ARM_RC_GROUP_2;
    return HEAVY_ARM_RC_HOLD;
}

static float stick(float value)
{
    return isfinite(value) ? fmaxf(-1.f, fminf(1.f, value)) : 0.f;
}

static bool sticks_centered(const HeavyArmInput *in)
{
    const float deadband = .05f;
    return fabsf(in->left_x) <= deadband && fabsf(in->left_y) <= deadband &&
           fabsf(in->right_x) <= deadband && fabsf(in->right_y) <= deadband;
}

static HeavyArmGripperEvent gripper_event(HeavyArmState *state, int16_t dial,
                                          bool allowed)
{
    const int threshold = 330;
    const int center = 100;
    if (!allowed) {
        state->dial_released = false;
        return HEAVY_ARM_GRIPPER_NONE;
    }
    if (dial >= -center && dial <= center) state->dial_released = true;
    if (!state->dial_released || (dial > -threshold && dial < threshold))
        return HEAVY_ARM_GRIPPER_NONE;
    state->dial_released = false;
    return dial > 0 ? HEAVY_ARM_GRIPPER_OPEN : HEAVY_ARM_GRIPPER_CLOSE;
}

bool heavy_arm_cmd_step(HeavyArmState *state, const HeavyArmHomeConfig *cfg,
                         const HeavyArmInput *input, float dt_s, HeavyArmOutput *out)
{
    if (!out) return false;
    *out = (HeavyArmOutput){0};
    if (!state || !cfg || !input) return false;

    const HeavyArmSelection selection = heavy_arm_cmd_selection(input);
    if (selection == HEAVY_ARM_RC_DISABLED) {
        *state = (HeavyArmState){0};
        out->mode = HEAVY_ARM_DISABLED;
        out->disable_all = true;
        return true;
    }
    if (!isfinite(dt_s) || dt_s <= 0.f) return false;
    out->home_done = state->home_done;
    if (input->joint_feedback_paused) {
        if (state->home.phase) state->home_retrigger = true;
        state->home_trigger_released = false;
        state->home = (HeavyArmHomeState){0};
        state->dial_released = false;
        state->wait_neutral = true;
        out->mode = HEAVY_ARM_WAIT_FEEDBACK;
        return true;
    }
    if (state->wait_neutral) {
        if (input->rc_fresh && sticks_centered(input)) state->wait_neutral = false;
        out->mode = HEAVY_ARM_WAIT_NEUTRAL;
        return true;
    }
    if (state->home_retrigger && selection != HEAVY_ARM_RC_GROUP_1)
        state->home_trigger_released = true;
    if (selection == HEAVY_ARM_RC_LOST || selection == HEAVY_ARM_RC_OUTSIDE) {
        state->home = (HeavyArmHomeState){0};
        state->dial_released = false;
        out->home_done = state->home_done;
        return true;
    }

    out->mode = HEAVY_ARM_WAIT_READY;
    if (!input->arm_ready || !input->joint_feedback_fresh ||
        !heavy_arm_home_feedback_valid(input->q, input->qd)) {
        state->home = (HeavyArmHomeState){0};
        state->dial_released = false;
        return true;
    }
    if (cfg->require_home && !state->home_done) {
        out->mode = HEAVY_ARM_WAIT_HOME;
        if (!cfg->calibrated) return true;
        if (!heavy_arm_home_config_valid(cfg)) return false;
        if (!state->home.phase && selection != HEAVY_ARM_RC_GROUP_1) return true;
        if (state->home_retrigger && !state->home_trigger_released) return true;
        state->home_retrigger = false;
        if (!heavy_arm_home_step(&state->home, cfg, input->q, input->qd, dt_s,
                                 out->q_ref, out->qd_ref, &state->home_done))
            return false;
        out->home_reference_valid = true;
        out->mode = HEAVY_ARM_HOMING;
        out->home_done = state->home_done;
        return true;
    }

    if (selection == HEAVY_ARM_RC_GROUP_1) {
        out->mode = HEAVY_ARM_HAND_GROUP_1;
        out->stick[1] = stick(input->left_y);
        out->stick[2] = stick(input->right_y);
        out->stick[3] = stick(input->right_x);
    } else if (selection == HEAVY_ARM_RC_GROUP_2) {
        out->mode = HEAVY_ARM_HAND_GROUP_2;
        out->stick[4] = stick(input->left_y);
        out->stick[5] = stick(input->left_x);
        out->stick[6] = stick(input->right_x);
    } else {
        out->mode = HEAVY_ARM_IDLE;
    }
    out->gripper = gripper_event(state, input->dial,
                                 input->gripper_ready && out->mode != HEAVY_ARM_IDLE);
    return true;
}
