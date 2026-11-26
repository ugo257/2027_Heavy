"""Large independent workspace survey; no controller/model tuning.

Select position/orientation-diverse goals from new Sobol states, then verify
zero-origin, cross-region, and fixed-orientation targets in the exact C planner.
All selection rejections and execution failures remain in the final artifacts.
"""
from pathlib import Path
import argparse,collections,concurrent.futures,ctypes as C,hashlib,json,multiprocessing,sys,time
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from scipy.stats import qmc
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'python'),str(ROOT/'sim'),str(ROOT/'tests')]
from arm import *
from planner import Planner
from motor_io import MotorIO
from planner_acceptance import simulate

SEED=25112573
class Road(C.Structure):
    _fields_=[('count',U16),('degree',U16),('tag',C.c_uint32),('step',F),('q',VN*1280)]

def bind(a):
    a.lib.arm_configuration_check.argtypes=[C.POINTER(Model),C.POINTER(F),F,C.POINTER(Workspace)]
    a.lib.arm_edge_check.argtypes=[C.POINTER(Model),C.POINTER(F),C.POINTER(F),F,C.POINTER(Workspace)]
    a.lib.arm_motor_reference_validate.argtypes=[C.POINTER(Model),C.POINTER(MotorMap),C.POINTER(Reference),C.POINTER(Workspace)]

def farthest(features,count):
    """Greedy max-min on scaled Cartesian/rotation-matrix features."""
    if count>=len(features):return np.arange(len(features))
    d=np.full(len(features),np.inf);chosen=[]
    at=int(np.argmax(np.linalg.norm(features-features.mean(axis=0),axis=1)))
    for _ in range(count):
        chosen.append(at);delta=features-features[at];d=np.minimum(d,np.einsum('ij,ij->i',delta,delta));d[chosen]=-1;at=int(np.argmax(d))
    return np.array(chosen)

def input_fingerprint():
    paths=[ROOT/'build/libarm_core.so',ROOT/'build/libarm_dm_bridge.so',ROOT/'sim/scene.xml',Path(__file__),ROOT/'tests/planner_acceptance.py']
    return {str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}

def select_goals(a):
    bind(a);lo=np.array(a.model.q_min);hi=np.array(a.model.q_max)
    qs=qmc.scale(qmc.Sobol(N,scramble=True,seed=SEED).random_base2(17),lo,hi)
    status=np.zeros(len(qs),dtype=np.int16);positions=np.empty((len(qs),3),dtype=np.float32)
    eligible=[];poses=[];boundary=[];counts=collections.Counter()
    for i,q in enumerate(qs):
        code=a.lib.arm_configuration_check(C.byref(a.model),arr(q),.001,C.byref(a.work))
        status[i]=code;counts[a.error(code)]+=1;p=a.fk(q);positions[i]=p.p
        if not code:
            eligible.append(i);poses.append([*p.p,*p.quat]);boundary.append(bool(np.min(np.minimum((q-lo)/(hi-lo),(hi-q)/(hi-lo)))<.05))
    eligible=np.array(eligible);poses=np.array(poses);boundary=np.array(boundary)
    print('SURVEY',len(qs),dict(counts),'valid',len(eligible),flush=True)
    # Candidate set is independent of the shipped roadmap's training states.
    # Check attachment to its zero-connected component, retaining every reject.
    a.lib.arm_roadmap_default.restype=C.POINTER(Road);road=a.lib.arm_roadmap_default().contents
    rq=np.array([list(road.q[i]) for i in range(road.count)]);tree=cKDTree(rq)
    R=Rotation.from_quat(poses[:,[4,5,6,3]]).as_matrix().reshape(-1,9)
    features=np.column_stack([poses[:,:3]/.15,R*.4])
    candidates=[]
    # Interior is the primary stratum; near-limit configurations are reported
    # separately, not silently discarded after an unfavorable execution result.
    for is_boundary,wanted in [(False,384),(True,128)]:
        ix=np.flatnonzero(boundary==is_boundary)
        ranked=ix[farthest(features[ix],min(len(ix),wanted*2))]
        accepted=0
        for x in ranked:
            q=qs[eligible[x]];dist,nearest=tree.query(q,k=8);link=-1;reasons=[]
            for dd,n in zip(np.atleast_1d(dist),np.atleast_1d(nearest)):
                if dd>2.5:reasons.append('attachment_radius');continue
                code=a.lib.arm_edge_check(C.byref(a.model),arr(q),arr(rq[n]),.02,C.byref(a.work))
                if not code:link=int(n);break
                reasons.append(a.error(code))
            row={'sobol_index':int(eligible[x]),'known_q':q.tolist(),'pose':poses[x].tolist(),'stratum':'boundary' if is_boundary else 'interior','roadmap_connection':link,'connection_rejections':reasons}
            candidates.append(row)
            if link>=0:accepted+=1
            if accepted==wanted:break
        assert accepted==wanted,(is_boundary,accepted,wanted)
    selected=[c for c in candidates if c['roadmap_connection']>=0]
    assert len(selected)==512
    np.savez_compressed(ROOT/'reports/broad_workspace_samples.npz',position_m=positions,status=status,selected_sobol_index=np.array([c['sobol_index'] for c in selected]))
    valid_pos=positions[status==0];selected_pose=np.array([c['pose'] for c in selected])
    report={'sample_count':len(qs),'seed':SEED,'survey_counts':dict(counts),'joint_min_rad':lo.tolist(),'joint_max_rad':hi.tolist(),
      'configuration_filter':'existing planning margin=0.02rad, collision margin=1mm, existing singular threshold and 85 percent static joint torque envelope',
      'selection':'greedy max-min over XYZ/0.15m and 0.4*rotation-matrix entries; 384 interior +128 boundary; new Sobol sequence; no online/closed-loop results used in selection',
      'boundary_definition':'within outer 5 percent of any provisional joint interval',
      'connection_filter':'known configuration joins shipped zero-connected roadmap via one of 8 nearest nodes, Euclidean joint distance<=2.5rad; C edge step<=0.02rad',
      'valid_tcp_bounds_m':[valid_pos.min(axis=0).tolist(),valid_pos.max(axis=0).tolist()],
      'selected_tcp_bounds_m':[selected_pose[:,:3].min(axis=0).tolist(),selected_pose[:,:3].max(axis=0).tolist()],
      'occupied_4cm_voxels':int(len(np.unique(np.floor(valid_pos/.04).astype(int),axis=0))),
      'selected_4cm_voxels':int(len(np.unique(np.floor(selected_pose[:,:3]/.04).astype(int),axis=0))),
      'attachment_candidates':candidates,'selected':selected}
    return report

_A=None
def worker_init():
    global _A
    _A=Arm();bind(_A)

def audit_plan(a,p,io):
    """Independent denser check: 129 time samples per segment, no retiming."""
    ref=Reference();peak_v=peak_acc=peak_tau=0.;checks=0
    begin=0.
    for end in list(p.segment_end[:p.count-1]):
        for t in np.linspace(begin,end,129):
            code=a.lib.arm_plan_sample(C.byref(p),float(t),C.byref(ref))
            if code:return {'passed':False,'reason':a.error(code),'time_s':float(t),'checks':checks}
            code=a.lib.arm_configuration_check(C.byref(a.model),ref.q,.001,C.byref(a.work))
            if code:return {'passed':False,'reason':a.error(code),'time_s':float(t),'checks':checks}
            code=a.lib.arm_motor_reference_validate(C.byref(a.model),C.byref(io.map),C.byref(ref),C.byref(a.work))
            if code:return {'passed':False,'reason':'motor_'+a.error(code),'time_s':float(t),'checks':checks}
            peak_v=max(peak_v,float(np.max(abs(np.array(ref.qd))/np.array(a.model.v_max))))
            peak_acc=max(peak_acc,float(np.max(abs(np.array(ref.qdd))/np.array(a.model.a_max))))
            tau=a.vector('arm_rnea',np.array(ref.q),np.array(ref.qd),np.array(ref.qdd))
            peak_tau=max(peak_tau,float(np.max(abs(tau)/np.array(a.model.tau_max))));checks+=1
            if peak_v>1.0001 or peak_acc>1.0001 or peak_tau>.8501:return {'passed':False,'reason':'dense_joint_constraint','time_s':float(t),'checks':checks,'v_ratio':peak_v,'a_ratio':peak_acc,'tau_ratio':peak_tau}
        begin=end
    return {'passed':True,'checks':checks,'peak_velocity_ratio':peak_v,'peak_acceleration_ratio':peak_acc,'peak_torque_ratio':peak_tau}

def run_case(case):
    a=_A;planner=Planner(a);io=MotorIO(a);p=Plan();started=time.monotonic()
    target=pose(case['target_pose'][:3],case['target_pose'][3:])
    code,calls=planner.solve(case['start_q'],target,p,io.map,limit=500000)
    result=dict(case,result=a.error(code),planner_stats=planner.stats(),step_calls=calls,host_planning_s=time.monotonic()-started,
      ik_success=bool(planner.stats()['ik_success']),path_found=bool(planner.stats()['path_found']),trajectory_executable=False)
    if not code:
        result.update(duration_s=float(p.duration),knots=int(p.count),path_joint_knots=[list(p.knots[k]) for k in range(p.count)],segment_end_s=list(p.segment_end[:p.count-1]))
        result['dense_audit']=audit_plan(a,p,io);result['trajectory_executable']=result['dense_audit']['passed']
        if case['simulate'] and result['trajectory_executable']:result['closed_loop']=simulate(a,p,case['start_q'])
    result['host_elapsed_s']=time.monotonic()-started
    return result

def counts(cases):
    out={}
    for group in sorted({c['group'] for c in cases}):
        rows=[c for c in cases if c['group']==group];executed=[c for c in rows if 'closed_loop' in c]
        out[group]={'targets':len(rows),'ik_success':sum(c['ik_success'] for c in rows),'path_found':sum(c['path_found'] for c in rows),
          'trajectory_executable':sum(c['trajectory_executable'] for c in rows),'simulations_requested':sum(c['simulate'] for c in rows),
          'simulations_executed':len(executed),'closed_loop_passed':sum(c['closed_loop']['passed'] for c in executed),
          'planner_results':dict(collections.Counter(c['result'] for c in rows)),
          'closed_loop_failures':dict(collections.Counter(c['closed_loop'].get('phase')+':'+c['closed_loop'].get('reason','') for c in executed if not c['closed_loop']['passed']))}
    return out

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--workers',type=int,default=3);ap.add_argument('--resume',action='store_true');args=ap.parse_args()
    path=ROOT/'reports/broad_workspace.json';fingerprint=input_fingerprint();start=time.monotonic()
    if args.resume and path.exists():
        report=json.loads(path.read_text());assert report['input_sha256']==fingerprint,'inputs changed; do not mix runs'
        survey=report['survey'];print('RESUME',len(report['cases']),flush=True)
    else:
        survey=select_goals(Arm());report={'date':'2026-11-25','input_sha256':fingerprint,'survey':survey,'cases':[],
          'units':'m rad s N.m; quaternion wxyz','thresholds':{'position_m':.005,'orientation_deg':2,'joint_speed_rad_s':.03,'controller_settle_s':.5,'additional_hold_s':1.,'execution_check_s':.001},
          'motor_simulation':{'command_and_feedback_hz':500,'feedback_delay_ms':2,'actual_DM_codec':True,'mapping':'identity simulation only'},
          'planning_work_limit':500000,'step_work':32,'hardware_tested':False,'finite_sampling_not_global_proof':True}
    chosen=survey['selected'];jobs=[];zero=[0.]*N
    for i,c in enumerate(chosen):jobs.append({'id':f'zero_{i:03}','group':'from_zero','target_index':i,'stratum':c['stratum'],'known_target_q':c['known_q'],
      'target_pose':c['pose'],'start_q':zero,'simulate':i%2==0})
    for i in range(128):
        src=(i*7+13)%512;dst=(i*11+271)%512
        if src==dst:dst=(dst+257)%512
        jobs.append({'id':f'cross_{i:03}','group':'cross_region','target_index':dst,'start_index':src,'stratum':chosen[dst]['stratum'],
          'known_target_q':chosen[dst]['known_q'],'target_pose':chosen[dst]['pose'],'start_q':chosen[src]['known_q'],'simulate':i%2==0})
    fixed=list(Arm().fk(np.zeros(N)).quat)
    for i in range(128):
        dst=i*4;jobs.append({'id':f'fixed_{i:03}','group':'fixed_CAD_zero_orientation','target_index':dst,'stratum':chosen[dst]['stratum'],
          'known_target_q':None,'target_pose':chosen[dst]['pose'][:3]+fixed,'start_q':zero,'simulate':False})
    report['requested_cases']=len(jobs);done={c['id'] for c in report['cases']};pending=[c for c in jobs if c['id'] not in done]
    report['complete']=False
    def save():
        report['counts']=counts(report['cases']);report['elapsed_s_current_session']=time.monotonic()-start
        path.write_text(json.dumps(report,indent=2)+'\n')
    save()
    with concurrent.futures.ProcessPoolExecutor(max_workers=args.workers,mp_context=multiprocessing.get_context('spawn'),initializer=worker_init) as pool:
        futures={pool.submit(run_case,j):j for j in pending}
        for future in concurrent.futures.as_completed(futures):
            case=futures[future]
            try:row=future.result()
            except Exception as e:row=dict(case,result='HARNESS_ERROR',error=repr(e),ik_success=False,path_found=False,trajectory_executable=False)
            report['cases'].append(row)
            if len(report['cases'])%8==0 or len(report['cases'])==len(jobs):
                save();print('PROGRESS',len(report['cases']),'/',len(jobs),'elapsed',round(time.monotonic()-start,1),'counts',report['counts'],flush=True)
    report['cases'].sort(key=lambda c:c['id']);report['complete']=True;save();print('FINAL',report['counts'],flush=True)
if __name__=='__main__':main()
