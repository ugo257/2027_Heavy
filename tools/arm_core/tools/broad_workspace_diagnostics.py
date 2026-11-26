"""Read-only failure triage using original inputs, no planner/controller edits."""
from pathlib import Path
import ctypes as C,json,sys
import numpy as np
import mujoco
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'python'),str(ROOT/'sim')]
from arm import *
from planner import Planner
from motor_io import MotorIO

def main():
    report=json.loads((ROOT/'reports/broad_workspace.json').read_text());assert report['complete']
    a=Arm();p=Planner(a);io=MotorIO(a)
    cl=[];dense=[];rejected=[]
    for c in report['cases']:
        if 'closed_loop' in c and not c['closed_loop']['passed']:
            r=c['closed_loop'];actual=max(r.get('true_speed_peak_last_2s',[0]));decoded=max(r.get('decoded_speed_peak_last_2s',[0]))
            category=('runtime_'+r['reason'] if r['phase']!='settle' else 'position_or_orientation_error' if r.get('position_mm',0)>5 or r.get('orientation_deg',0)>2
                      else 'true_low_speed_oscillation' if actual>.03 else 'decoded_speed_threshold' if decoded>.03 else 'settle_window_not_maintained')
            cl.append({'case':c['id'],'category':category,'true_speed_peak_last_2s':actual,'decoded_speed_peak_last_2s':decoded,
              'position_mm':r.get('position_mm'),'orientation_deg':r.get('orientation_deg')})
        if c.get('dense_audit',{}).get('reason')=='COLLISION':
            plan=Plan();plan.count=c['knots'];plan.type=2;plan.valid=1;plan.duration=c['duration_s']
            for k,q in enumerate(c['path_joint_knots']):plan.knots[k][:]=q
            plan.segment_end[:plan.count-1]=c['segment_end_s'];ref=Reference()
            code=a.lib.arm_plan_sample(C.byref(plan),c['dense_audit']['time_s'],C.byref(ref));assert not code
            zero_margin=a.call('arm_collision',ref.q,0);m=mujoco.MjModel.from_xml_path(str(ROOT/'sim/scene.xml'));d=mujoco.MjData(m);d.qpos[:]=ref.q;mujoco.mj_forward(m,d)
            dense.append({'case':c['id'],'time_s':c['dense_audit']['time_s'],'q':list(ref.q),'zero_margin_collision':a.error(zero_margin),
              'mujoco_negative_contacts':[{'geom1':mujoco.mj_id2name(m,mujoco.mjtObj.mjOBJ_GEOM,int(x.geom[0])),
                'geom2':mujoco.mj_id2name(m,mujoco.mjtObj.mjOBJ_GEOM,int(x.geom[1])),'distance_m':float(x.dist)} for x in d.contact if x.dist<0]})
        if c['result']!='OK' and c['known_target_q'] is not None:
            target=pose(c['target_pose'][:3],c['target_pose'][3:]);plan=Plan();code,calls=p.solve(c['start_q'],target,plan,io.map)
            # Replay must reproduce the reported planning status.
            assert a.error(code)==c['result'],(c['id'],a.error(code),c['result'])
            rejected.append({'case':c['id'],'result':a.error(code),'stats':p.stats(),'plan_count':int(plan.count),
              'path_joint_knots':[list(plan.knots[k]) for k in range(plan.count)],'duration_s':float(plan.duration),
              'segment_end_s':list(plan.segment_end[:max(0,plan.count-1)])})
    import collections
    result={'no_model_or_controller_changes':True,'closed_loop_failures':cl,'closed_loop_categories':dict(collections.Counter(x['category'] for x in cl)),
      'dense_collision_rejections':dense,'planning_rejections_reproduced':rejected}
    (ROOT/'reports/broad_workspace_diagnostics.json').write_text(json.dumps(result,indent=2)+'\n')
    print('DIAGNOSTICS',result['closed_loop_categories'],'dense collisions',len(dense),'replayed rejected',len(rejected))
if __name__=='__main__':main()
