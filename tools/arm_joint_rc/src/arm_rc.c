#include "arm_rc.h"
#include <math.h>

ArmResult arm_rc_axis_defaults(unsigned axis, ArmRcAxisConfig *cfg)
{
    static const float kp[ARM_N] = {39.6f, 92.4f, 66.f, 1.43f, 1.584f, .506f, .143f};
    static const float kd[ARM_N] = {5.44f, 12.8f, 7.68f, .24f, .248f, .104f, .0288f};
    static const float accel[ARM_N] = {.65f, .65f, .80f, 1.f, 1.f, 1.2f, 1.5f};
    if (!cfg || axis >= ARM_N) return ARM_BAD_INPUT;
    *cfg = (ArmRcAxisConfig){kp[axis], kd[axis], .05f, accel[axis], .05f};
    return ARM_OK;
}

ArmResult arm_rc_axis_config_validate(const ArmRcAxisConfig *cfg)
{
    if (!cfg || !isfinite(cfg->kp) || cfg->kp < 0.f ||
        !isfinite(cfg->kd) || cfg->kd < 0.f ||
        !isfinite(cfg->jog_v) || cfg->jog_v < 0.f ||
        !isfinite(cfg->jog_a) || cfg->jog_a <= 0.f ||
        !isfinite(cfg->deadband) || cfg->deadband < 0.f || cfg->deadband >= 1.f)
        return ARM_BAD_INPUT;
    return ARM_OK;
}

ArmResult arm_rc_axis_reset(ArmRcAxisReference *ref, float measured_q)
{
    return arm_rc_axis_target(ref, measured_q);
}

ArmResult arm_rc_axis_jog(const ArmRcAxisConfig *cfg, ArmRcAxisReference *ref,
                         float stick, float dt)
{
    if (!isfinite(dt) || dt <= 0.f) return ARM_DT_ERROR;
    if (arm_rc_axis_config_validate(cfg) || !ref || !isfinite(stick) ||
        fabsf(stick) > 1.f || !isfinite(ref->q) || !isfinite(ref->qd))
        return ARM_BAD_INPUT;

    const float scaled = fmaxf(0.f, fabsf(stick) - cfg->deadband) / (1.f - cfg->deadband);
    const float desired = copysignf(cfg->jog_v * scaled, stick);
    const float delta = desired - ref->qd;
    const float ramp_time = fabsf(delta) / cfg->jog_a;
    const float ramp = fminf(dt, ramp_time);
    const float next_v = ramp_time <= dt ? desired : ref->qd + copysignf(cfg->jog_a * ramp, delta);
    const float next_q = ref->q + .5f * (ref->qd + next_v) * ramp + next_v * (dt - ramp);
    if (!isfinite(next_q) || !isfinite(next_v)) return ARM_BAD_INPUT;
    *ref = (ArmRcAxisReference){next_q, next_v};
    return ARM_OK;
}

ArmResult arm_rc_axis_target(ArmRcAxisReference *ref, float q)
{
    if (!ref || !isfinite(q)) return ARM_BAD_INPUT;
    *ref = (ArmRcAxisReference){q, 0.f};
    return ARM_OK;
}

ArmResult arm_rc_axis_pd(const ArmRcAxisConfig *cfg, const ArmRcAxisReference *ref,
                        float q, float qd, float gravity, float *torque)
{
    if (!cfg || !ref || !torque) return ARM_BAD_INPUT;
    const float value = gravity + cfg->kp * (ref->q - q) + cfg->kd * (ref->qd - qd);
    if (!isfinite(value)) return ARM_BAD_INPUT;
    *torque = value;
    return ARM_OK;
}

const char *arm_result_string(ArmResult r)
{
    static const char *const names[] = {
        "OK", "BAD_INPUT", "LIMIT", "UNREACHABLE", "SINGULAR", "COLLISION",
        "TORQUE_LIMIT", "BUSY", "FEEDBACK_LOST", "ESTOP", "DT_ERROR",
        "NOT_CALIBRATED", "MOTOR_FAULT", "IN_PROGRESS", "BUDGET_EXHAUSTED",
        "LOCAL_IK_FAILED", "ROADMAP_DISCONNECTED", "CAPACITY", "MODEL_MISMATCH"
    };
    return (unsigned)r < sizeof(names)/sizeof(names[0]) ? names[r] : "UNKNOWN";
}

