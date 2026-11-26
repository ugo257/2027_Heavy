"""Offline witness search: a found solution proves reachability, no solution
does not prove global unreachability. Uses the same bounded C LM, not scipy IK.
"""
from pathlib import Path
import concurrent.futures,ctypes as C,json,multiprocessing,sys
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'python'))
from arm import *
from planner import IKTask
class Road(C.Structure):_fields_=[('count',U16),('degree',U16),('tag',C.c_uint32),('step',F),('q',VN*1280),('pose',Pose*1280)]
def solve(c):
    a=Arm();lib=a.lib;P=C.POINTER;lib.arm_roadmap_default.restype=P(Road);road=lib.arm_roadmap_default().contents
    lib.arm_ik_begin.argtypes=[P(Model),P(Pose),P(F),U16,P(IKTask)];lib.arm_ik_step.argtypes=[P(Model),P(IKTask),U16,P(Workspace)]
    lib.arm_configuration_check.argtypes=[P(Model),P(F),F,P(Workspace)]
    target=pose(c['target_pose'][:3],c['target_pose'][3:]);D=Rotation.from_quat(np.roll(np.array(target.quat),-1))
    scores=[]
    for k in range(road.count):
        p=road.pose[k];R=Rotation.from_quat(np.roll(np.array(p.quat),-1));scores.append(np.linalg.norm(np.array(p.p)-target.p)**2+.15**2*(D*R.inv()).magnitude()**2)
    order=np.argsort(scores);attempts=0;math_solutions=0;rejected={};iterations=0
    # The original valid q has the requested position, but not this orientation.
    seeds=[c['position_witness_q']]+[list(road.q[k]) for k in order]
    for q in seeds:
        task=IKTask();code=lib.arm_ik_begin(C.byref(a.model),C.byref(target),arr(q),1000,C.byref(task));task.bound_margin=a.model.planning_limit_margin
        if code==13:code=lib.arm_ik_step(C.byref(a.model),C.byref(task),1001,C.byref(a.work))
        attempts+=1;iterations+=task.info.iterations
        if not code:
            math_solutions+=1;constraint=lib.arm_configuration_check(C.byref(a.model),task.q,.001,C.byref(a.work))
            if not constraint:
                return dict(case=c['id'],status='reachable_witness_found',attempts=attempts,iterations=iterations,q=list(task.q),position_error_m=task.info.position_error,orientation_error_rad=task.info.orientation_error)
            reason=a.error(constraint);rejected[reason]=rejected.get(reason,0)+1
    return dict(case=c['id'],status='no_witness_within_offline_budget',attempts=attempts,iterations=iterations,mathematical_solutions=math_solutions,constraint_rejections=rejected,
      interpretation='Not a global infeasibility proof; may reflect joint bounds, pose reachability, collision, or local solver failure.')
def main():
    import argparse
    ap=argparse.ArgumentParser();ap.add_argument('--workers',type=int,default=3);args=ap.parse_args()
    report=json.loads((ROOT/'reports/ideal_kinematics.json').read_text());assert report['complete']
    original=json.loads((ROOT/'reports/broad_workspace.json').read_text());selected=original['survey']['selected'];jobs=[]
    for c in report['cases']:
        if c['group']=='fixed_CAD_zero_orientation' and not c.get('ideal',{}).get('passed'):
            x=dict(c);index=int(c['id'].split('_')[1])*4;x['position_witness_q']=selected[index]['known_q'];jobs.append(x)
    output={'scope':'offline diagnostic, original position witness +all1280 roadmap seeds, 1000 iterations/seed, same C LM and geometry constraints','global_unreachability_proven':False,'cases':[]}
    with concurrent.futures.ProcessPoolExecutor(max_workers=args.workers,mp_context=multiprocessing.get_context('spawn')) as pool:
        for c in pool.map(solve,jobs):output['cases'].append(c);print('WITNESS',c['case'],c['status'],c['attempts'],flush=True)
    from collections import Counter
    output['counts']=dict(Counter(c['status'] for c in output['cases']));(ROOT/'reports/fixed_orientation_witness.json').write_text(json.dumps(output,indent=2)+'\n');print(output['counts'])
if __name__=='__main__':main()
