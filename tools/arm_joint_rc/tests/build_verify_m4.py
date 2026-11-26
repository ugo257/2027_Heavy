"""Build the freestanding core and check the DM glue against the Heavy headers."""
from pathlib import Path
import argparse
import json
import re
import shutil
import subprocess

ROOT = Path(__file__).resolve().parents[1]
FLAGS = ["-std=c11","-mcpu=cortex-m4","-mthumb","-mfpu=fpv4-sp-d16",
         "-mfloat-abi=hard","-O2","-Wall","-Wextra","-Werror",
         "-Wno-misleading-indentation","-ffunction-sections","-fdata-sections","-fstack-usage"]

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cc", default=shutil.which("arm-none-eabi-gcc") or
                    r"D:\Embedded-cmaketools\14.3 rel1\bin\arm-none-eabi-gcc.exe")
    ap.add_argument("--firmware",type=Path,default=ROOT.parents[1])
    args=ap.parse_args()
    cc=Path(args.cc)
    def tool(name):
        return str(cc.with_name(cc.name.replace("gcc",name)))
    def run(*cmd):
        subprocess.run([str(x) for x in cmd],check=True)
    out=ROOT/"build/cortex_m4"
    out.mkdir(parents=True,exist_ok=True)
    inc=["-I"+str(ROOT/"include")]
    objects=[]
    for source in sorted((ROOT/"src").glob("*.c")):
        obj=out/(source.stem+".o")
        run(cc,*FLAGS,*inc,"-c",source,"-o",obj)
        objects.append(obj)
    archive=out/"libarm_joint_rc.a"
    run(tool("ar"),"rcs",archive,*objects)
    symbols=subprocess.check_output([tool("nm"),"--defined-only","--extern-only",str(archive)],text=True)
    assert all(re.search(r"\b"+s+r"\b",symbols) for s in
               ("arm_rc_axis_jog","arm_rc_axis_pd","arm_fk","arm_mass_matrix","arm_gravity","arm_motor_state","arm_motor_torque"))
    assert not re.search(r"\barm_(ik|planner|roadmap)\w*\b",symbols)

    fw=args.firmware
    dirs={p.parent for folder in ("application","bsp","modules","Core/Inc","USB_DEVICE")
          for p in (fw/folder).rglob("*.h")}
    dirs.update(fw/p for p in
        ("Drivers/STM32F4xx_HAL_Driver/Inc","Drivers/STM32F4xx_HAL_Driver/Inc/Legacy",
         "Drivers/CMSIS/Include","Drivers/CMSIS/Device/ST/STM32F4xx/Include",
         "Middlewares/Third_Party/FreeRTOS/Source/include",
         "Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2",
         "Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F",
         "Middlewares/ST/ARM/DSP/Inc"))
    overlay=ROOT/"integration"
    includes=["-I"+str(overlay/"driver"),*inc,"-I"+str(overlay),*["-I"+str(d) for d in sorted(dirs)]]
    for source in (overlay/"arm_rc_dm.c",overlay/"driver/bsp_can.c"):
        run(cc,*FLAGS,*includes,"-DUSE_HAL_DRIVER","-DARM_MATH_CM4","-DSTM32F407xx",
            "-Wno-unused-parameter","-c",source,"-o",out/(source.stem+".o"))
    probe=out/"sizes.c"
    probe.write_text('#include "arm_rc_dm.h"\nchar size_arm_rc_dm[sizeof(ArmRcDm)];\n')
    run(cc,*FLAGS,*includes,"-DUSE_HAL_DRIVER","-DSTM32F407xx","-c",probe,"-o",out/"sizes.o")
    nm=subprocess.check_output([tool("nm"),"-S","-t","d",str(out/"sizes.o")],text=True)
    size=int(re.search(r"\d+\s+(\d+)\s+\w\s+size_arm_rc_dm",nm).group(1))
    stacks={}
    for p in out.glob("*.su"):
        for line in p.read_text().splitlines():
            chunks=line.split("\t")
            if len(chunks)>=3:
                stacks[chunks[0].split(":")[-1]]=int(chunks[1])
    report={"cortex_m4_hard_float":True,"arm_rc_dm_static_bytes":size,
            "core_archive_bytes":archive.stat().st_size,"IK_symbols":False,
            "compile_against_heavy_headers":True,"hardware_timing_measured":False,
            "full_firmware_linked":False,"static_stack_bytes_per_function":stacks}
    (ROOT/"reports/m4_build.json").write_text(json.dumps(report,indent=2)+"\n")
    print({k:v for k,v in report.items() if k!="static_stack_bytes_per_function"})

if __name__ == "__main__":
    main()
