#!/usr/bin/env python3
"""Reuse the existing private QEMU/compiler installation for a bounded graph test."""
import argparse
import json
import os
import shlex
import shutil
from pathlib import Path
import subprocess
import time

ROOT = Path(__file__).resolve().parents[2]
OLD = Path('/home/slam/j6m-dev-b/runtime/yolo11_compile_20261019_j4liv6zx')
SITE = ROOT/'runtime/x86_solution_20261101/site'


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--timeout', type=int, default=180)
    parser.add_argument('--link-only', action='store_true')
    parser.add_argument('--graph', choices=('probe', 'batch', 'batch_channels', 'batch_time', 'step', 'step_channels'), default='probe')
    parser.add_argument('--opt', type=int, choices=(0, 1, 2), default=0)
    parser.add_argument('--converted', type=Path)
    parser.add_argument('--jobs', type=int, default=1)
    parser.add_argument('--max-time-per-fc', type=float, default=0.)
    parser.add_argument('--cache-dir', type=Path)
    parser.add_argument('--engine', choices=('qemu','box64'), default='qemu')
    parser.add_argument('--box64', type=Path, default=ROOT/'runtime/igo_box64_20261107/build/box64')
    args = parser.parse_args()
    output = args.output.resolve(); output.mkdir(parents=True, exist_ok=True)
    temp = ROOT/('runtime/igo_box64_tmp' if args.engine == 'box64' else 'runtime/igo_bpu_tmp')
    temp.mkdir(parents=True, exist_ok=True)
    sysroot = OLD/'emulation/x86-jammy'
    library_path = ':'.join(map(str, [OLD/'emulation/python310/python/lib',
        sysroot/'lib/x86_64-linux-gnu', sysroot/'usr/lib/x86_64-linux-gnu',
        SITE/'hbdk4/compiler/_mlir_libs', OLD/'sdk-python/numpy.libs']))
    env = {k: v for k, v in os.environ.items() if k not in ('LD_LIBRARY_PATH', 'PYTHONHOME', 'PYTHONPATH')}
    env.update(PYTHONPATH=str(SITE)+':'+str(OLD/'sdk-python'), PYTHONNOUSERSITE='1',
               PYTHONDONTWRITEBYTECODE='1', OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1',
               IGO_COMPILER_SITE=str(SITE), IGO_EXECUTION_MODE='qemu-x86-on-aarch64',
               IGO_QEMU=str(OLD/'emulation/qemu10/usr/bin/qemu-x86_64'), IGO_X86_SYSROOT=str(sysroot),
               TMPDIR=str(temp), XDG_CACHE_HOME=str(temp))
    runner = [str(OLD/'emulation/qemu10/usr/bin/qemu-x86_64'), '-cpu', 'max',
              '-L', str(sysroot), '-E', 'LD_LIBRARY_PATH='+library_path]
    if args.engine == 'box64':
        box = args.box64.resolve(strict=True)
        runner = [str(box)]
        # Only this private process uses Box64; keep the proven QEMU child
        # linker wrapper, and do not register an interpreter with binfmt.
        env.update(IGO_EXECUTION_MODE='box64-x86-on-aarch64; qemu child linker',
                   BOX64_LD_LIBRARY_PATH=library_path, BOX64_LOG='1', BOX64_NOBANNER='1', BOX64_DYNAREC='1',
                   BOX64_EMULATED_LIBS='libstdc++.so.6:libgcc_s.so.1',
                   BOX64_DYNAREC_FASTNAN='0', BOX64_DYNAREC_FASTROUND='0')
    # hbdk-lld itself starts its bundled x86 ld.lld. Interpose a shell wrapper
    # only in this private mount namespace; keep the installed wheel read-only.
    ld = SITE/'hbdk4/compiler/_mlir_libs/ld.lld'
    real = temp/'native_ld/ld.lld'
    real.parent.mkdir(parents=True, exist_ok=True)
    if not real.exists():
        shutil.copy2(ld, real)
    wrapper = temp/'ld.lld.wrapper'
    wrapper.write_text('#!/bin/sh\nexec '+shlex.join([env['IGO_QEMU'], '-cpu', 'max', '-L', str(sysroot),
                       '-E', 'LD_LIBRARY_PATH='+library_path, str(real)])+' "$@"\n')
    wrapper.chmod(0o755)
    command = ['bwrap', '--die-with-parent', '--ro-bind', '/', '/', '--bind', str(ROOT), str(ROOT),
               '--dev', '/dev', '--proc', '/proc', '--unshare-net', '--bind', str(temp), '/tmp',
               '--ro-bind', str(wrapper), str(ld),
               '--chdir', str(output), *runner,
               str(OLD/'emulation/python310/python/bin/python3'), '-B',
               str(ROOT/'tools/igo_bpu/compile.py'), '--output', str(output), '--graph', args.graph,
               '--opt', str(args.opt), '--jobs', str(args.jobs), '--max-time-per-fc', str(args.max_time_per_fc)]
    if args.converted:
        command += ['--converted', str(args.converted.resolve())]
    if args.cache_dir:
        command += ['--cache-dir', str(args.cache_dir.resolve())]
    if args.link_only:
        command.append('--link-only')
    start = time.monotonic()
    with (output/'compiler.log').open('w') as log:
        try:
            code = subprocess.run(command, env=env, stdout=log, stderr=subprocess.STDOUT,
                                  timeout=args.timeout).returncode
        except subprocess.TimeoutExpired:
            code = 124
    (output/'process.json').write_text(json.dumps({'returncode': code, 'elapsed_s': time.monotonic()-start,
                                                  'command': command}, indent=2)+'\n')
    raise SystemExit(code)


if __name__ == '__main__':
    main()
