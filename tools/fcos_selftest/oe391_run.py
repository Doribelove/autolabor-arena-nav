#!/usr/bin/env python3
"""Run OE 3.9.1 PTQ tools in the existing private x86 emulator.

Only this process uses the new wheels/linker wrapper. Original SDK installs,
system Python and hardware services are not modified.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import time
import zipfile

ROOT=Path(__file__).resolve().parents[2]
OLD=Path('/home/slam/j6m-dev-b/runtime/yolo11_compile_20261019_j4liv6zx')
WORK=ROOT/'runtime/fcos_goal_20261108/oe391_ptq'
SDK=ROOT/'runtime/oe391_20261101/horizon_j6_open_explorer_v3.9.1-py310_20260821/package/host/ai_toolchain'
COMPILER=ROOT/'runtime/x86_solution_20261101/site'


def prepare():
    site=WORK/'site';site.mkdir(parents=True,exist_ok=True);records=[]
    wheels=[SDK/name for name in ['hmct-2.8.4-cp310-cp310-linux_x86_64.whl','horizon_tc_ui-3.5.16-py3-none-any.whl']]
    wheels+=sorted((WORK/'wheels').glob('opencv_python_headless-4.6.0.66-*.whl'))
    for wheel in wheels:
        name=wheel.name;digest=hashlib.sha256(wheel.read_bytes()).hexdigest();marker=site/(name+'.sha256')
        if not marker.exists():
            with zipfile.ZipFile(wheel)as z:
                for path in z.namelist():
                    if path.endswith('/'):continue
                    relative=Path(path)
                    if relative.is_absolute()or'..'in relative.parts:raise ValueError('Invalid wheel member')
                    parts=relative.parts
                    if '.data' in parts[0]:
                        if len(parts)<3 or parts[1]not in ('purelib','platlib'):continue
                        relative=Path(*parts[2:])
                    target=site/relative;target.parent.mkdir(parents=True,exist_ok=True);target.write_bytes(z.read(path))
            marker.write_text(digest)
        elif marker.read_text()!=digest:raise ValueError('SDK wheel changed')
        records.append(dict(wheel=str(wheel),sha256=digest))
    (WORK/'wheels.json').write_text(json.dumps(records,indent=2));return site


def main():
    p=argparse.ArgumentParser();p.add_argument('--timeout',type=int,default=180)
    p.add_argument('--engine',choices=['box64','qemu'],default='box64')
    p.add_argument('--cwd',type=Path,default=ROOT)
    p.add_argument('--report',type=Path)
    p.add_argument('--preload-mode',choices=['full','minimal'],default='full')
    p.add_argument('command',nargs=argparse.REMAINDER);args=p.parse_args()
    if args.command and args.command[0]=='--':args.command=args.command[1:]
    if not args.command:raise ValueError('Pass a Python script and its arguments')
    site=prepare();key=hashlib.sha256((str(args.cwd.resolve())+args.engine+args.preload_mode).encode()).hexdigest()[:12]
    temp=WORK/'temp'/key;temp.mkdir(parents=True,exist_ok=True)
    sysroot=OLD/'emulation/x86-jammy';oldsite=OLD/'sdk-python'
    libs=[OLD/'emulation/python310/python/lib',sysroot/'lib/x86_64-linux-gnu',sysroot/'usr/lib/x86_64-linux-gnu',
        COMPILER/'hbdk4/compiler/_mlir_libs',site/'hmct/compiler',site/'hmct/ir/horizon_onnx',
        site/'hmct/horizon_onnxruntime',oldsite/'torch/lib',OLD/'scipy111/scipy.libs',*site.glob('*.libs'),*oldsite.glob('*.libs')]
    library_path=':'.join(str(v)for v in libs if v.is_dir())
    env={k:v for k,v in os.environ.items()if k not in ('LD_LIBRARY_PATH','PYTHONHOME','PYTHONPATH')}
    env.update(PYTHONPATH=':'.join(map(str,[site,COMPILER,OLD/'scipy111',oldsite])),PYTHONNOUSERSITE='1',PYTHONDONTWRITEBYTECODE='1',
        FCOS_OE_ENGINE=args.engine,
        FCOS_OE_PRELOAD=args.preload_mode,
        OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1',CUDA_VISIBLE_DEVICES='',
        BOX64_LD_LIBRARY_PATH=library_path,BOX64_NOBANNER='1',BOX64_LOG='0',BOX64_DYNAREC='1',
        BOX64_EMULATED_LIBS='libstdc++.so.6:libgcc_s.so.1:libgomp.so.1',BOX64_DYNAREC_STRONGMEM='3',
        BOX64_DYNAREC_SAFEFLAGS='2',BOX64_DYNAREC_FASTNAN='0',BOX64_DYNAREC_FASTROUND='0',
        TMPDIR=str(temp),XDG_CACHE_HOME=str(WORK/'cache'),MPLCONFIGDIR=str(WORK/'matplotlib'),MPLBACKEND='Agg',TORCH_HOME=str(WORK/'torch_cache'))
    for name in ['cache','matplotlib','torch_cache']:(WORK/name).mkdir(exist_ok=True)
    ld=COMPILER/'hbdk4/compiler/_mlir_libs/ld.lld';real=temp/'native_ld/ld.lld';real.parent.mkdir(parents=True,exist_ok=True)
    if not real.exists():shutil.copy2(ld,real)
    wrapper=temp/'ld.lld.wrapper'
    wrapper.write_text('#!/bin/sh\nexec '+shlex.join([str(OLD/'emulation/qemu10/usr/bin/qemu-x86_64'),'-cpu','max','-L',str(sysroot),'-E','LD_LIBRARY_PATH='+library_path,str(real)])+' "$@"\n');wrapper.chmod(0o755)
    runner=ROOT/'runtime/igo_box64_20261107/build/box64'
    guest=[str(runner)]if args.engine=='box64'else[str(OLD/'emulation/qemu10/usr/bin/qemu-x86_64'),'-cpu','max','-L',str(sysroot),'-E','LD_LIBRARY_PATH='+library_path]
    command=['bwrap','--die-with-parent','--ro-bind','/','/','--bind',str(ROOT),str(ROOT),'--dev','/dev','--proc','/proc',
        '--unshare-net','--bind',str(temp),'/tmp','--ro-bind',str(wrapper),str(ld),'--chdir',str(args.cwd.resolve()),
        *guest,str(OLD/'emulation/python310/python/bin/python3'),'-B',str(ROOT/'tools/fcos_selftest/oe391_entry.py'),*args.command]
    start=time.monotonic()
    try:code=subprocess.run(command,env=env,timeout=args.timeout).returncode
    except subprocess.TimeoutExpired:code=124
    report=dict(returncode=code,elapsed_s=time.monotonic()-start,host_arch=os.uname().machine,emulator=args.engine,preload_mode=args.preload_mode,command=command,
        packages_site=str(site),compiler_site=str(COMPILER),original_packages_unchanged=True)
    report_path=args.report or WORK/'last_process.json';report_path.parent.mkdir(parents=True,exist_ok=True)
    report_path.write_text(json.dumps(report,indent=2));raise SystemExit(code)


if __name__=='__main__':main()
