"""Run the same per-axis C reference and PD code in the nominal MuJoCo plant."""
import ctypes as C
import json
import mujoco
import numpy as np
from binding import AxisConfig, AxisReference, Core, F, N, ROOT

DT = .001
JOG_STEPS = 800
HOLD_STEPS = 1200


def run(core, model, selected):
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    config = [AxisConfig() for _ in range(N)]
    refs = [AxisReference() for _ in range(N)]
    for j in range(N):
        assert core.lib.arm_rc_axis_defaults(j, config[j]) == 0
        assert core.lib.arm_rc_axis_reset(refs[j], data.qpos[j]) == 0

    request = np.zeros(N)
    if selected is None:
        request[:] = [.8, -.8, .8, -.8, .8, -.8, .8]
    else:
        request[selected] = 1
    torque = F()
    peak_error = np.zeros(N)
    clipped_ticks = contact_ticks = 0
    for k in range(JOG_STEPS + HOLD_STEPS):
        g = core.vector("arm_gravity", data.qpos)
        for j in range(N):
            stick = request[j] if k < JOG_STEPS else 0.
            assert core.lib.arm_rc_axis_jog(config[j], refs[j], stick, DT) == 0
            assert core.lib.arm_rc_axis_pd(config[j], refs[j], data.qpos[j], data.qvel[j],
                                           g[j], C.byref(torque)) == 0
            data.ctrl[j] = torque.value
        clipped_ticks += int(np.any(np.abs(data.ctrl) > model.actuator_ctrlrange[:, 1]))
        mujoco.mj_step(model, data)
        ref_q = np.array([ref.q for ref in refs])
        peak_error = np.maximum(peak_error, np.abs(ref_q - data.qpos))
        contact_ticks += int(any(contact.dist < -1e-7 for contact in data.contact))

    moved = request != 0
    end_error = float(np.max(np.abs(ref_q - data.qpos)))
    end_speed = float(np.max(np.abs(data.qvel)))
    passed = bool(np.all(data.qpos[moved] * np.sign(request[moved]) > .02)
                  and end_error < .005 and end_speed < .01
                  and not clipped_ticks and not contact_ticks)
    return {
        "jogged_axis": selected if selected is not None else "all",
        "ok": passed,
        "peak_error_rad": float(np.max(peak_error)),
        "end_error_rad": end_error,
        "end_speed_rad_s": end_speed,
        "torque_clipped_ticks": clipped_ticks,
        "contact_ticks": contact_ticks,
    }


def main():
    core = Core()
    model = mujoco.MjModel.from_xml_path(str(ROOT / "sim/scene.xml"))
    model.opt.timestep = DT
    cases = [run(core, model, axis) for axis in [*range(N), None]]
    report = {
        "configuration": "CAD zero, nominal fixed base, gripper fixed, exact feedback and 1 ms torque update",
        "pass": sum(case["ok"] for case in cases),
        "total": len(cases),
        "cases": cases,
    }
    (ROOT / "reports/control_validation.json").write_text(json.dumps(report, indent=2) + "\n")
    print(f'MuJoCo: {report["pass"]}/{report["total"]} jog-and-hold cases pass')
    assert all(case["ok"] for case in cases), [case for case in cases if not case["ok"]]


if __name__ == "__main__":
    main()
