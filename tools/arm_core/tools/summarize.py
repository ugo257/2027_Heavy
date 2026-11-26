"""Summarize final optimization results and fingerprint release inputs."""
from pathlib import Path
import json,hashlib
from ideal_report import main as report
ROOT=Path(__file__).resolve().parents[1]
def main():
    report()
    manifest={str(p.relative_to(ROOT)).replace('\\','/'):hashlib.sha256(p.read_bytes()).hexdigest()
      for folder in ['src','include','config','integration','sim','python','tests','tools']
      for p in (ROOT/folder).rglob('*') if p.is_file() and '__pycache__' not in p.parts}
    for relative in ['README.md','查看理想运动学.bat','CMakeLists.txt','build/libarm_core.so','build/libarm_dm_bridge.so','build/cortex_m4/libarm_core.a','../arm_description/README.md','../arm_description/requirements.txt','../arm_description/heavy_arm.urdf','../arm_description/heavy_arm.xml','../arm_description/model_config.json','../arm_description/model_definition.json','../arm_description/tools/cad_reference/assembly_mates.json','../arm_description/tools/cad_reference/source_manifest.json']:
        manifest[relative]=hashlib.sha256((ROOT/relative).read_bytes()).hexdigest()
    for p in (ROOT/'reports').iterdir():
        if p.suffix.lower() not in {'.json','.md','.csv','.png','.npz'}:continue
        if p.name!='source_manifest.json':manifest['reports/'+p.name]=hashlib.sha256(p.read_bytes()).hexdigest()
    (ROOT/'reports/source_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
if __name__=='__main__':main()
