"""PC-side ctypes for the exported C code. Firmware never imports this file."""
from pathlib import Path
import ctypes as C
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
N = 7
F, U8, U16, E = C.c_float, C.c_uint8, C.c_uint16, C.c_int
VN, V3, V4, M3 = F*N, F*3, F*4, F*9

class Pose(C.Structure):
    _fields_ = [("p",V3), ("quat",V4)]
class Box(C.Structure):
    _fields_ = [("center",V3), ("half",V3)]
class Capsule(C.Structure):
    _fields_ = [("link",U8), ("a",V3), ("b",V3), ("radius",F)]
class OBB(C.Structure):
    _fields_ = [("link",U8), ("center",V3), ("half",V3), ("R",M3)]
class Model(C.Structure):
    _fields_ = [("offset",V3*N),("axis",V3*N),("mass",VN),("com",V3*N),
                ("inertia",M3*N),("tcp_p",V3),("tcp_R",M3),("gravity",V3),
                ("base_mass",F),("base_com",V3)]
    _fields_ += [(k,VN) for k in "q_min q_max v_max a_max tau_max tau_rate kp kd".split()]
    _fields_ += [(k,F) for k in "position_tol orientation_tol settle_s feedback_timeout_s singular_min ik_damping orientation_scale planning_limit_margin".split()]
    _fields_ += [("ik_iterations",U16),("capsule_count",U8),("pair_count",U8),
                 ("obstacle_count",U8),("hardware_calibrated",U8),
                 ("capsules",Capsule*12),("pairs",(U8*2)*24),("obstacles",Box*8),
                 ("obb_count",U16),("obb_pair_count",U16),("obbs",OBB*24),("obb_pairs",(U8*2)*256)]
class Workspace(C.Structure):
    _fields_ = [("R",M3*N)] + [(k,V3*N) for k in "p z pc w alpha acc force moment".split()]
    _fields_ += [("mat",F*36),("rhs",F*6)]
class AxisConfig(C.Structure):
    _fields_ = [(key, F) for key in ("kp", "kd", "jog_v", "jog_a", "deadband")]

class AxisReference(C.Structure):
    _fields_ = [("q", F), ("qd", F)]


def vec(values):
    return VN(*values)

class Core:
    def __init__(self):
        self.lib = C.CDLL(str(ROOT / "build/libarm_joint_rc.so"))
        P = C.POINTER
        bindings = {
            "arm_model_default": (None,[P(Model)]),
            "arm_rc_axis_defaults": (E, [C.c_uint, P(AxisConfig)]),
            "arm_rc_axis_reset": (E, [P(AxisReference), F]),
            "arm_rc_axis_jog": (E, [P(AxisConfig), P(AxisReference), F, F]),
            "arm_rc_axis_target": (E, [P(AxisReference), F]),
            "arm_rc_axis_pd": (E, [P(AxisConfig), P(AxisReference), F, F, F, P(F)]),
            "arm_fk": (E,[P(Model),P(F),P(Pose),P(Workspace)]),
            "arm_collision": (E,[P(Model),P(F),F,P(Workspace)]),
            "arm_gravity": (E,[P(Model),P(F),P(F),P(Workspace)]),
            "arm_mass_matrix": (E,[P(Model),P(F),P(F),P(Workspace)]),
            "arm_rnea": (E,[P(Model),P(F),P(F),P(F),P(F),P(Workspace)]),
        }
        for name, (res, args) in bindings.items():
            fn = getattr(self.lib, name)
            fn.restype, fn.argtypes = res, args
        self.model, self.work = Model(), Workspace()
        self.lib.arm_model_default(C.byref(self.model))

    def call(self, name, *args):
        return getattr(self.lib, name)(C.byref(self.model), *args, C.byref(self.work))

    def vector(self, name, q, *args, count=N):
        out = (F*count)()
        assert self.call(name, vec(q), *(vec(x) for x in args), out) == 0
        return np.array(out)
