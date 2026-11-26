"""Check the exported model and DH against the shipped URDF and native C."""
from pathlib import Path
import ctypes as C
import json
import sys
import numpy as np
import pinocchio as pin
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "sim"))
from binding import Core, Pose, F, N, vec

def maxdiff(a, b):
    return float(np.max(np.abs(a - b)))

def main():
    c = Core()
    pm = pin.buildModelFromUrdf(str(ROOT / "model/heavy_arm.urdf"))
    data = pm.createData()
    fid = pm.getFrameId("tcp")
    dh = json.loads((ROOT / "model/dh_reference.json").read_text())
    rng = np.random.default_rng(1126)
    results = {key: 0. for key in ("DH_transform", "FK_position", "FK_rotation", "mass", "gravity", "RNEA")}
    for q in rng.uniform(c.model.q_min, c.model.q_max, (300, N)):
        v, a = rng.uniform(-1, 1, (2, N))
        Q = pin.integrate(pm, pin.neutral(pm), q)
        pin.framesForwardKinematics(pm, data, Q)
        reference = data.oMf[fid].homogeneous.copy()
        pose = Pose()
        assert c.call("arm_fk", vec(q), C.byref(pose)) == 0
        ours = np.eye(4)
        ours[:3, 3] = pose.p
        ours[:3, :3] = Rotation.from_quat(np.roll(np.array(pose.quat), -1)).as_matrix()
        T = np.array(dh["T_B_D0"])
        for i, row in enumerate(dh["rows"]):
            theta = q[i] + row["theta0_rad"]
            ct, st = np.cos(theta), np.sin(theta)
            ca, sa = np.cos(row["alpha_rad"]), np.sin(row["alpha_rad"])
            l, d = row["a_m"], row["d_m"]
            T = T @ np.array([[ct,-st*ca, st*sa,l*ct],[st,ct*ca,-ct*sa,l*st],
                              [0,sa,ca,d],[0,0,0,1]])
        T = T @ np.array(dh["T_DN_TCP"])
        M = c.vector("arm_mass_matrix", q, count=N*N).reshape(N,N)
        g = c.vector("arm_gravity", q)
        tau = c.vector("arm_rnea", q, v, a)
        checks = {
            "DH_transform": maxdiff(T, ours),
            "FK_position": maxdiff(ours[:3,3], reference[:3,3]),
            "FK_rotation": maxdiff(ours[:3,:3], reference[:3,:3]),
            "mass": maxdiff(M, pin.crba(pm, data, Q)),
            "gravity": maxdiff(g, pin.computeGeneralizedGravity(pm, data, Q)),
            "RNEA": maxdiff(tau, pin.rnea(pm, data, Q, v, a)),
        }
        assert np.min(np.linalg.eigvalsh(M)) > 0
        for name, value in checks.items():
            results[name] = max(results[name], value)
    for key, tol in zip(results, (2e-6, 2e-6, 2e-6, 2e-5, 1e-4, 2e-4)):
        assert results[key] < tol, (key, results[key], tol)
    report = {"states": 300, "max_absolute_errors": results}
    (ROOT/"reports/model_validation.json").write_text(json.dumps(report, indent=2)+"\n")
    print(report)

if __name__ == "__main__":
    main()
