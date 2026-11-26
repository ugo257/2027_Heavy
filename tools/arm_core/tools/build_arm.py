from pathlib import Path
import subprocess,json,re
ROOT=Path(__file__).resolve().parents[1];CC=Path(r'D:\Embedded-cmaketools\14.3 rel1\bin\arm-none-eabi-gcc.exe');AR=CC.with_name('arm-none-eabi-ar.exe');SIZE=CC.with_name('arm-none-eabi-size.exe')
def main():
    out=ROOT/'build/cortex_m4';out.mkdir(parents=True,exist_ok=True)
    flags=['-std=c11','-mcpu=cortex-m4','-mthumb','-mfpu=fpv4-sp-d16','-mfloat-abi=hard','-O2','-Wall','-Wextra','-Werror','-Wno-misleading-indentation','-fstack-usage','-ffunction-sections','-fdata-sections','-I',str(ROOT/'include')]
    objects=[]
    for source in sorted((ROOT/'src').glob('*.c')):
        obj=out/(source.stem+'.o');subprocess.run([str(CC),*flags,'-c',str(source),'-o',str(obj)],check=True);objects.append(obj)
    subprocess.run([str(AR),'rcs',str(out/'libarm_core.a'),*[str(o) for o in objects]],check=True)
    size=subprocess.check_output([str(SIZE),*[str(o) for o in objects]],text=True)
    stacks=[]
    for obj in objects:
        path=obj.with_suffix('.su')
        for line in path.read_text().splitlines():
            parts=line.split('\t')
            if len(parts)>=3:stacks.append({'function':parts[0].split(':')[-1],'bytes':int(parts[1]),'allocation':parts[2]})
    probe=out/'size_probe.c';probe_obj=out/'size_probe.o'
    probe.write_text('#include "arm_planner.h"\n'+''.join(f'char size_{name}[sizeof({ctype})];\n' for name,ctype in [('planner','ArmPlanner'),('roadmap','ArmRoadmap'),('model','ArmModel'),('workspace','ArmWorkspace'),('plan','ArmPlan'),('controller','ArmController')]))
    subprocess.run([str(CC),*flags,'-c',str(probe),'-o',str(probe_obj)],check=True)
    nm=subprocess.check_output([str(CC.with_name('arm-none-eabi-nm.exe')),'--print-size','--radix=d',str(probe_obj)],text=True)
    sizes={match.group(2):int(match.group(1)) for match in re.finditer(r'\d+\s+(\d+)\s+\w\s+size_(\w+)',nm)}
    assert sizes['planner']<=32768 and sizes['roadmap']<=131072
    report={'target':'Cortex-M4 fpv4-sp-d16 hard-float C11 O2','library':'build/cortex_m4/libarm_core.a','size_output':size,
      'target_static_sizes':sizes,'static_stack_per_function':sorted(stacks,key=lambda x:-x['bytes']),'on_board_WCET_measured':False,
      'warning':'Static per-function stack is not call-chain stack/high-water mark; libm and RTOS overhead not measured. Link -lm. No full firmware or hardware acceptance yet.'}
    (ROOT/'reports/arm_build.json').write_text(json.dumps(report,indent=2));print(size);print('Largest stack functions:',report['static_stack_per_function'][:8])
if __name__=='__main__':main()
