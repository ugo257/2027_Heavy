"""Exact-reference MuJoCo playback: no motor, feedback, PD or mj_step."""
from pathlib import Path
import ctypes as C,json,sys
import numpy as np
import mujoco
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'python')]
from arm import *
from planner import Planner

def target_case(case=2,broad_id=None):
    if broad_id:
        report=json.loads((ROOT/'reports/broad_workspace.json').read_text())
        item=next((c for c in report['cases'] if c['id']==broad_id),None)
        if item is None:raise ValueError(f'Unknown broad workspace case: {broad_id}')
        return np.array(item['start_q']),pose(item['target_pose'][:3],item['target_pose'][3:])
    goals=json.loads((ROOT/'tests/data/acceptance_v03.json').read_text())['zero_to_32']
    if not 0<=case<len(goals):raise ValueError('case must be in 0..31')
    a=Arm();return np.zeros(N),a.fk(goals[case])

def plan_target(start,target,line=False):
    a=Arm();p=Plan();planner=Planner(a)
    code,calls=planner.solve(start,target,p,line=line)
    if code:raise RuntimeError(f'C planner: {a.error(code)}; {planner.stats()}')
    return a,p,planner.stats()

def exact_state(a,p,m,d,t):
    ref=Reference();code=a.lib.arm_plan_sample(C.byref(p),float(t),C.byref(ref))
    if code:raise RuntimeError(a.error(code))
    # The reference is treated as exact actual motion. No force integration.
    d.qpos[:]=ref.q;d.qvel[:]=ref.qd;d.time=float(t);d.ctrl[:]=0
    mujoco.mj_forward(m,d)
    return ref

def pose_error(m,d,target):
    site=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_SITE,'tcp')
    D=Rotation.from_quat(np.roll(np.array(target.quat),-1)).as_matrix()
    return float(np.linalg.norm(d.site_xpos[site]-target.p)),float(Rotation.from_matrix(D@d.site_xmat[site].reshape(3,3).T).magnitude())

def trace(a,p,samples=201):
    m=mujoco.MjModel.from_xml_path(str(ROOT/'sim/scene.xml'));d=mujoco.MjData(m);rows=[]
    for t in np.linspace(0,p.duration,samples):
        ref=exact_state(a,p,m,d,t);site=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_SITE,'tcp');tcp=a.fk(np.array(ref.q))
        R=Rotation.from_quat(np.roll(np.array(tcp.quat),-1)).as_matrix()
        if np.max(abs(d.site_xpos[site]-tcp.p))>2e-6 or np.max(abs(d.site_xmat[site].reshape(3,3)-R))>2e-6:raise RuntimeError('C/MuJoCo FK mismatch')
        if a.call('arm_collision',ref.q,.001):raise RuntimeError('Reference violates collision margin')
        ep,er=pose_error(m,d,p.target);rows.append([float(t),*ref.q,*d.site_xpos[site],ep,er])
    return np.asarray(rows)

def draw(scene,target,path,actual):
    def sphere(p,r,color):
        if scene.ngeom>=scene.maxgeom:return
        mujoco.mjv_initGeom(scene.geoms[scene.ngeom],mujoco.mjtGeom.mjGEOM_SPHERE,np.array([r]*3),np.array(p,dtype=float),np.eye(3).ravel(),np.array(color,dtype=np.float32));scene.ngeom+=1
    def line(a,b,color,width=2):
        if scene.ngeom>=scene.maxgeom:return
        g=scene.geoms[scene.ngeom];mujoco.mjv_initGeom(g,mujoco.mjtGeom.mjGEOM_LINE,np.ones(3),np.zeros(3),np.eye(3).ravel(),np.array(color,dtype=np.float32))
        mujoco.mjv_connector(g,mujoco.mjtGeom.mjGEOM_LINE,width,np.array(a,dtype=float),np.array(b,dtype=float));scene.ngeom+=1
    for a,b in zip(path[:-1],path[1:]):line(a,b,[.2,.55,1,1])
    sphere(target.p,.008,[1,.25,.05,.8]);sphere(actual,.005,[.1,1,.2,1])
    R=Rotation.from_quat(np.roll(np.array(target.quat),-1)).as_matrix()
    for k,col in enumerate([[1,0,0,1],[0,1,0,1],[0,.3,1,1]]):line(target.p,np.array(target.p)+R[:,k]*.05,col,3)

def main():
    import argparse,time
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--case',type=int,default=2);ap.add_argument('--broad-id');ap.add_argument('--line',action='store_true');ap.add_argument('--speed',type=float,default=1.);ap.add_argument('--headless',action='store_true');ap.add_argument('--render');ap.add_argument('--target',type=float,nargs=7,metavar=('X','Y','Z','QW','QX','QY','QZ'));args=ap.parse_args()
    if not np.isfinite(args.speed) or args.speed<=0:ap.error('speed must be positive')
    start,target=target_case(args.case,args.broad_id)
    if args.target:target=pose(args.target[:3],args.target[3:])
    a,p,stats=plan_target(start,target,args.line);data=trace(a,p)
    print(json.dumps({'mode':'ideal reference q(t), no controller/DM feedback/dynamics integration','duration_s':p.duration,'knots':p.count,
      'planner':stats,'final_position_error_m':float(data[-1,-2]),'final_orientation_error_rad':float(data[-1,-1])},indent=2),flush=True)
    if args.headless and not args.render:return
    m=mujoco.MjModel.from_xml_path(str(ROOT/'sim/scene.xml'));d=mujoco.MjData(m)
    camera=mujoco.MjvCamera();mujoco.mjv_defaultCamera(camera);camera.lookat[:]=[.03,-.05,.32];camera.distance=1.35;camera.azimuth=130;camera.elevation=-20
    opt=mujoco.MjvOption();opt.geomgroup[3]=0
    if args.render:
        from PIL import Image
        exact_state(a,p,m,d,p.duration);site=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_SITE,'tcp')
        with mujoco.Renderer(m,height=960,width=1280) as renderer:
            renderer.update_scene(d,camera=camera,scene_option=opt);draw(renderer.scene,target,data[:,8:11],d.site_xpos[site]);Image.fromarray(renderer.render()).save(args.render)
        print(args.render);return
    from mujoco import viewer
    with viewer.launch_passive(m,d) as v:
        v.cam.lookat[:]=camera.lookat;v.cam.distance=camera.distance;v.cam.azimuth=camera.azimuth;v.cam.elevation=camera.elevation;v.opt.geomgroup[3]=0
        begin=time.monotonic();site=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_SITE,'tcp')
        while v.is_running():
            t=min((time.monotonic()-begin)*args.speed,p.duration);exact_state(a,p,m,d,t)
            with v.lock():v.user_scn.ngeom=0;draw(v.user_scn,target,data[:,8:11],d.site_xpos[site])
            v.sync();time.sleep(1/60)
if __name__=='__main__':main()
