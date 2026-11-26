"""Frozen known-solvable IK, from-zero paths, and exact-C MuJoCo execution."""
from pathlib import Path
import sys,json,ctypes as C,time
import numpy as np,mujoco
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT/'python'),str(ROOT/'sim')]
from arm import *
from planner import Planner
from motor_io import MotorIO

def simulate(a,p,start,hold=1.):
    m=mujoco.MjModel.from_xml_path(str(ROOT/'sim/scene.xml'));d=mujoco.MjData(m);d.qpos[:]=start;mujoco.mj_forward(m,d)
    io=MotorIO(a);s=State(arr(start),arr(np.zeros(N)),0,1,0,0);io.feedback(start,np.zeros(N),s);ctrl=Controller();out=Output()
    code=a.call('arm_control_init',ctrl,s)
    if not code:io.configure_controller(ctrl)
    if not code:code=a.lib.arm_control_start(C.byref(a.model),C.byref(ctrl),C.byref(s),C.byref(p))
    if code:return {'passed':False,'phase':'start','reason':a.error(code)}
    hist=[];raw_history=[];good_since=None;site=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_SITE,'tcp');D=Rotation.from_quat(np.roll(np.array(p.target.quat),-1)).as_matrix()
    for k in range(int((p.duration+7)*1000)):
        hist.append((d.qpos.copy(),d.qvel.copy()))
        if k%2==0:io.feedback(*hist[max(0,k-2)],s)
        s.age_s=(2+k%2)*.001;code=a.call('arm_step',ctrl,s,.001,out)
        raw_history.append(list(s.qd))
        if code:return {'passed':False,'phase':'control','reason':a.error(code),'time_s':k*.001,'q':d.qpos.tolist()}
        if k%2==0:d.ctrl[:]=io.torque(out.tau)
        mujoco.mj_step(m,d)
        if any(w.number for w in d.warning):return {'passed':False,'phase':'simulation','reason':'warning'}
        ep=float(np.linalg.norm(d.site_xpos[site]-p.target.p));er=float(Rotation.from_matrix(D@d.site_xmat[site].reshape(3,3).T).magnitude())
        good=k*.001>=p.duration and ctrl.mode==3 and ep<=.005 and er<=np.deg2rad(2) and max(abs(d.qvel))<=.03
        if not good:good_since=None
        elif good_since is None:good_since=k*.001
        elif k*.001-good_since>=hold:return {'passed':True,'position_mm':ep*1000,'orientation_deg':np.rad2deg(er),'settled_s':k*.001}
    return {'passed':False,'phase':'settle','reason':'hold_window_not_met','position_mm':ep*1000,'orientation_deg':np.rad2deg(er),'final_speed':float(max(abs(d.qvel))),
      'true_speed_peak_last_2s':np.abs(np.array([h[1] for h in hist[-2000:]])).max(axis=0).tolist(),
      'decoded_speed_peak_last_2s':np.abs(np.array(raw_history[-2000:])).max(axis=0).tolist()}

def main():
    import argparse
    ap=argparse.ArgumentParser();ap.add_argument('--simulate',action='store_true');args=ap.parse_args()
    a=Arm();planner=Planner(a);base=json.loads((ROOT/'tests/data/acceptance_v03.json').read_text());report={'known_IK':[],'from_zero':[],'planner_RAM_bytes':planner.size,'hardware_tested':False}
    for i,c in enumerate(base['known_ik_failures']):
        target=a.fk(c['goal']);code,s=planner.inverse(c['start'],target)
        row={'case':i,'result':a.error(code),'solutions':s.solutions.count,'attempts':s.solutions.attempts,'work':s.work_used,'local_failures':s.solutions.local_failures,'budget_failures':s.solutions.budget_failures,'constraint_rejections':s.solutions.rejected_constraints}
        report['known_IK'].append(row);print('IK',row,flush=True)
    for i,q in enumerate(base['zero_to_32']):
        p=Plan();io=MotorIO(a);code,calls=planner.solve(np.zeros(N),a.fk(q),p,io.map)
        stats=planner.stats()
        row={'case':i,'target_known_q':q,'result':a.error(code),'step_calls':calls,'path_found':bool(stats['path_found']),'trajectory_executable':not code,'knots':p.count,'duration':p.duration,'planner_stats':stats}
        if not code:row['path_joint_knots']=[list(p.knots[k]) for k in range(p.count)];row['segment_end_s']=list(p.segment_end[:p.count-1])
        if not code:
            assert io.validate_plan(p)==0
            if args.simulate:row['closed_loop']=simulate(a,p,np.zeros(N))
        report['from_zero'].append(row);print('PATH',row,flush=True)
    report['counts']={'known_IK_success':sum(x['solutions']>0 for x in report['known_IK']),'known_IK_total':22,'zero_target_total':32,'zero_target_IK_success':sum(x['planner_stats']['ik_success']>0 for x in report['from_zero']),'path_found':sum(x['path_found'] for x in report['from_zero']),'trajectory_executable':sum(x['trajectory_executable'] for x in report['from_zero']),'closed_loop_passed':sum(x.get('closed_loop',{}).get('passed',False) for x in report['from_zero'])}
    output='planner_acceptance.json' if args.simulate else 'planner_only.json'
    (ROOT/'reports'/output).write_text(json.dumps(report,indent=2));print('RESULT',report['counts'],flush=True)
if __name__=='__main__':main()
