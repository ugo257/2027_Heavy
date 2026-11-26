"""Exact q(t) acceptance, separate from torque control and DM quantization.
Reuses every frozen broad-workspace target; never selects goals by outcome.
"""
from pathlib import Path
import argparse,collections,concurrent.futures,ctypes as C,hashlib,json,multiprocessing,sys,time
import numpy as np
import mujoco
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT/'python'),str(ROOT/'sim')]
from arm import *
from planner import Planner
from ideal import exact_state,pose_error

_A=None;_M=None;_D=None
def init_worker():
    global _A,_M,_D
    _A=Arm();_M=mujoco.MjModel.from_xml_path(str(ROOT/'sim/scene.xml'));_D=mujoco.MjData(_M)
    _A.lib.arm_configuration_check.argtypes=[C.POINTER(Model),C.POINTER(F),F,C.POINTER(Workspace)]

def verify(a,p,m,d):
    geom_checks=0;time_checks=0;worst_fk=worst_R=0.;min_sigma=float('inf');ref=Reference()
    # Independent quarter/mid-offset grids are not nested in the planner grid.
    for segment in range(p.count-1):
        qa=np.array(p.knots[segment]);qb=np.array(p.knots[segment+1]);n=max(1024,int(np.ceil(max(abs(qb-qa))/.0005)))
        for k in range(n+1):
            q=qa+(qb-qa)*k/n
            code=a.lib.arm_configuration_check(C.byref(a.model),arr(q),.001,C.byref(a.work));geom_checks+=1
            if code:return {'passed':False,'phase':'independent_geometry','reason':a.error(code),'segment':segment,'fraction':k/n,'q':q.tolist(),'geometry_checks':geom_checks}
        begin=0 if segment==0 else p.segment_end[segment-1];end=p.segment_end[segment]
        # 257 nonuniform exact-reference samples per segment: C -> MuJoCo FK,
        # scalar trajectory checks; the geometry grid above is much denser.
        u=np.linspace(0,1,257);times=begin+(end-begin)*(u**1.17)
        for t in times:
            ref=exact_state(a,p,m,d,t);tcp=a.fk(np.array(ref.q));site=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_SITE,'tcp')
            R=Rotation.from_quat(np.roll(np.array(tcp.quat),-1)).as_matrix()
            worst_fk=max(worst_fk,float(np.max(abs(d.site_xpos[site]-tcp.p))));worst_R=max(worst_R,float(np.max(abs(d.site_xmat[site].reshape(3,3)-R))))
            time_checks+=1
            if worst_fk>2e-6 or worst_R>2e-6:return {'passed':False,'phase':'FK_consistency','position_error_m':worst_fk,'rotation_matrix_error':worst_R}
            if max(abs(np.array(ref.qd))/np.array(a.model.v_max))>1.0001 or max(abs(np.array(ref.qdd))/np.array(a.model.a_max))>1.0001:
                return {'passed':False,'phase':'time_law','reason':'reference_velocity_or_acceleration'}
            if any(contact.dist< -1e-7 for contact in d.contact):return {'passed':False,'phase':'MuJoCo_contact','time_s':float(t)}
    exact_state(a,p,m,d,p.duration);ep,er=pose_error(m,d,p.target)
    start_ref=Reference();end_ref=Reference();a.lib.arm_plan_sample(C.byref(p),0,C.byref(start_ref));a.lib.arm_plan_sample(C.byref(p),p.duration,C.byref(end_ref))
    passed=ep<3e-5 and er<3e-4 and max(abs(np.array(end_ref.qd)))<1e-6 and max(abs(np.array(end_ref.qdd)))<1e-6
    return {'passed':bool(passed),'phase':'complete','geometry_checks':geom_checks,'MuJoCo_FK_samples':time_checks,
      'max_C_MuJoCo_FK_position_error_m':worst_fk,'max_C_MuJoCo_rotation_matrix_error':worst_R,
      'final_position_error_m':ep,'final_orientation_error_rad':er,
      'max_end_joint_speed_rad_s':float(max(abs(np.array(end_ref.qd)))),'max_end_joint_acceleration_rad_s2':float(max(abs(np.array(end_ref.qdd))))}

def run_case(case):
    a=_A;p=Plan();planner=Planner(a);target=pose(case['target_pose'][:3],case['target_pose'][3:]);start=time.monotonic()
    code,calls=planner.solve(case['start_q'],target,p,limit=500000)
    row=dict(case,result=a.error(code),planner_stats=planner.stats(),host_s=time.monotonic()-start)
    if not code:
        row.update(duration_s=p.duration,knots=p.count,path_joint_knots=[list(p.knots[k]) for k in range(p.count)],segment_end_s=list(p.segment_end[:p.count-1]))
        row['ideal']=verify(a,p,_M,_D)
    return row

def aggregate(rows):
    groups={}
    for group in sorted({r['group'] for r in rows}):
        rs=[r for r in rows if r['group']==group];groups[group]={'targets':len(rs),'IK_success':sum(r.get('planner_stats',{}).get('ik_success',0)>0 for r in rs),
          'path_found':sum(r.get('planner_stats',{}).get('path_found',0)>0 for r in rs),'trajectory_ready':sum(r['result']=='OK' for r in rs),
          'ideal_passed':sum(r.get('ideal',{}).get('passed',False) for r in rs),'results':dict(collections.Counter(r['result'] for r in rs))}
    return groups

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--workers',type=int,default=3);ap.add_argument('--resume',action='store_true');ap.add_argument('--regression-only',action='store_true');args=ap.parse_args()
    frozen=json.loads((ROOT/'reports/broad_workspace.json').read_text());reg=json.loads((ROOT/'tests/data/geometry_v04_failures.json').read_text())
    jobs=[]
    for x in frozen['cases']:
        if args.regression_only and x['id'] not in {c['id'] for c in reg['cases']}:continue
        jobs.append({k:x[k] for k in ['id','group','target_pose','start_q','known_target_q','stratum']})
    if not args.regression_only:
        a=Arm();base=json.loads((ROOT/'tests/data/acceptance_v03.json').read_text())
        for i,q in enumerate(base['zero_to_32']):
            tcp=a.fk(q);jobs.append({'id':f'baseline_{i:02}','group':'fixed_32','target_pose':[*tcp.p,*tcp.quat],'start_q':[0.]*N,'known_target_q':q,'stratum':'baseline'})
    out=ROOT/'reports'/('ideal_regression.json' if args.regression_only else 'ideal_kinematics.json')
    inputs=['src/arm_planner.c','src/arm_roadmap.c','build/libarm_core.so','sim/scene.xml','tests/ideal_kinematics.py','sim/ideal.py']
    hashes={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in inputs}
    if args.resume and out.exists():report=json.loads(out.read_text());assert report['input_sha256']==hashes
    else:report={'mode':'exact q(t); no control, no mj_step, no feedback codec','date':'2026-11-25','input_sha256':hashes,'frozen_broad_source':hashlib.sha256((ROOT/'reports/broad_workspace.json').read_bytes()).hexdigest(),
      'requested':len(jobs),'cases':[],'geometry_grid_max_joint_step_rad':.0005,'endpoint_tolerance_m':3e-5,'endpoint_orientation_tolerance_rad':3e-4,'continuous_collision_proof':False,'hardware_tested':False}
    done={r['id'] for r in report['cases']};pending=[j for j in jobs if j['id'] not in done];report['complete']=False;started=time.monotonic()
    def save():report['groups']=aggregate(report['cases']);report['elapsed_s_current_session']=time.monotonic()-started;out.write_text(json.dumps(report,indent=2)+'\n')
    save()
    with concurrent.futures.ProcessPoolExecutor(max_workers=args.workers,mp_context=multiprocessing.get_context('spawn'),initializer=init_worker) as pool:
        futures={pool.submit(run_case,j):j for j in pending}
        for f in concurrent.futures.as_completed(futures):
            try:row=f.result()
            except Exception as e:row=dict(futures[f],result='HARNESS_ERROR',error=repr(e))
            report['cases'].append(row)
            if len(report['cases'])%16==0 or len(report['cases'])==len(jobs):save();print('IDEAL',len(report['cases']),'/',len(jobs),report['groups'],flush=True)
    report['cases'].sort(key=lambda r:r['id']);report['complete']=True;save();print('FINAL',report['groups'],flush=True)
if __name__=='__main__':main()
