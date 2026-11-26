"""Regression for the added yaw axis and seven-axis configuration planning."""
from pathlib import Path
import ctypes as C,json,sys
import numpy as np
from scipy.spatial.transform import Rotation
import mujoco
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'python'),str(ROOT/'sim')]
from arm import *
from motor_io import MotorIO

def main():
    a=Arm();rng=np.random.default_rng(1125);pivot=np.array([.05,-.05,-.0105]);errors=[];gravity0=[]
    for _ in range(100):
        q=rng.uniform(-.6,.6,N);yaw=q[0];q[0]=0;before=a.fk(q);q[0]=yaw;after=a.fk(q)
        R=Rotation.from_rotvec([0,0,yaw]).as_matrix()
        errors.append(float(np.max(abs(np.array(after.p)-(pivot+R@(np.array(before.p)-pivot))))))
        gravity0.append(abs(float(a.vector('arm_gravity',q)[0])))
        J=a.vector('arm_jacobian',q,n=6*N).reshape(6,N)
        assert np.linalg.matrix_rank(J,tol=1e-5)==6
        assert np.max(abs(J[:3,0]-np.cross([0,0,1],np.array(after.p)-pivot)))<2e-6
    assert max(errors)<2e-6 and max(gravity0)<2e-5
    cases=[]
    for angle in [.5,-.5]:
        start=np.zeros(N);goal=np.zeros(N);goal[0]=angle
        plan=Plan();assert a.call('arm_plan_configuration',arr(start),arr(goal),plan)==0
        end=Reference();assert a.lib.arm_plan_sample(C.byref(plan),plan.duration,C.byref(end))==0
        assert np.max(abs(np.array(end.q)-goal))<2e-6
        assert np.max(abs(np.array(end.qd)))==0 and np.max(abs(np.array(end.qdd)))==0
        m=mujoco.MjModel.from_xml_path(str(ROOT/'sim/scene.xml'));d=mujoco.MjData(m)
        io=MotorIO(a);state=State(arr(start),arr(start),0,1,0,0);io.feedback(start,start,state)
        assert io.validate_plan(plan)==0
        c=Controller();out=Output();assert a.call('arm_control_init',c,state)==0;io.configure_controller(c)
        assert a.lib.arm_control_start(C.byref(a.model),C.byref(c),C.byref(state),C.byref(plan))==0
        history=[];settled=False
        for k in range(int((plan.duration+5)*1000)):
            history.append((d.qpos.copy(),d.qvel.copy()))
            if k%2==0:io.feedback(*history[max(0,k-2)],state)
            state.age_s=(2+k%2)*.001
            assert a.call('arm_step',c,state,.001,out)==0
            if k%2==0:d.ctrl[:]=io.torque(out.tau)
            mujoco.mj_step(m,d)
            if out.mode==3 and k*.001>plan.duration+.5:settled=True;break
        assert settled and np.max(abs(d.qpos-goal))<.005
        cases.append({'yaw_goal_rad':angle,'planned_duration_s':plan.duration,'settled_s':k*.001,'max_joint_error_rad':float(np.max(abs(d.qpos-goal))),'passed':True})
    # Model-level NaN rejection must include the newly added last joint.
    state.qd[N-1]=float('nan');assert a.call('arm_step',c,state,.001,out)==1 and not out.enable
    from planner import Planner
    from planner_acceptance import simulate
    line_plan=Plan();line_code,line_calls=Planner(a).solve(np.zeros(N),a.fk([.1,.12,-.1,.08,.1,.12,-.08]),line_plan,line=True)
    assert line_code==0;line_result=simulate(a,line_plan,np.zeros(N));assert line_result['passed']
    result={'incremental_line':dict(step_calls=line_calls,**line_result),'joint_count':N,'yaw_rigid_rotation_cases':100,'max_yaw_position_error_m':max(errors),
      'max_vertical_yaw_gravity_Nm':max(gravity0),'explicit_configuration_closed_loop':cases,'passed':True}
    (ROOT/'reports/seven_axis.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))

if __name__=='__main__':main()
