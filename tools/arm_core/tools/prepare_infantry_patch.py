"""Generate opt-in patches from the reviewed overlays; never overwrite them.
This script does not apply patches to the firmware project.
"""
from pathlib import Path
import hashlib,json,difflib
ROOT=Path(__file__).resolve().parents[1];FW=ROOT.parents[1]
def main():
    directory=ROOT/'integration/infantry';changes=[];manifest={}
    for original,overlay in [('modules/motor/DMmotor/DMmotor.h','DMmotor.h'),('modules/motor/DMmotor/DMmotor.c','DMmotor.c'),('bsp/can/bsp_can.c','bsp_can.c')]:
        p=FW/original;old=p.read_text(encoding='utf-8-sig');new=(directory/'driver'/overlay).read_text(encoding='utf-8')
        manifest[str(p)]=hashlib.sha256(p.read_bytes()).hexdigest()
        changes.extend(difflib.unified_diff(old.splitlines(True),new.splitlines(True),fromfile='a/'+original,tofile='b/'+original))
    (directory/'dm_driver.patch').write_text(''.join(changes),encoding='utf-8')
    (directory/'reference_hashes.json').write_text(json.dumps(manifest,indent=2)+'\n')
    print('Updated DM/BSP patch; firmware files unchanged.')
if __name__=='__main__':main()
