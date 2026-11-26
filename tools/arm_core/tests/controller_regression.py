"""Re-execute all fifteen frozen v0.3 controller failures without changing goals."""
from pathlib import Path
import json,sys,collections
import mujoco
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tests'))
from workspace import simulate
from arm import Arm
def main():
    base=json.loads((ROOT/'tests/data/acceptance_v03.json').read_text());a=Arm();results=[]
    for i,c in enumerate(base['failed_closed_loop']):
        m=mujoco.MjModel.from_xml_path(str(ROOT/'sim/scene.xml'))
        if c['perturbed']:
            m.body_mass[2:]*=1.1;m.body_inertia[2:]*=1.1;m.dof_damping[:]=.03;mujoco.mj_setConst(m,mujoco.MjData(m))
        out=simulate(a,m,c['start'],None if c['type']=='hold' else c['goal'],kind=c['type'],perturb=c['perturbed'],hold_s=2. if c['type']=='hold' else 1.)
        out['baseline_failure_index']=i;results.append(out);print(i,out['status'],out.get('final_position_mm'),flush=True)
    report={'cases':results,'counts':dict(collections.Counter(x['status'] for x in results)),
      'thresholds_unchanged':True,'position_mm':5,'orientation_deg':2,'joint_speed_rad_s':.03,'controller_settle_s':.5,
      'simulation_policy':'protocol-resolution position deadband; bounded hold integral; no velocity threshold relaxation','hardware_tested':False}
    (ROOT/'reports/controller_regression.json').write_text(json.dumps(report,indent=2));print('RESULT',report['counts'])
if __name__=='__main__':main()
