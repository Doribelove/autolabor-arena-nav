#!/usr/bin/env python3
"""Build a small, explicitly labelled IGO BPU operator experiment (OE 3.9.1).

This is not the whole IGO optimizer. No production navigation is modified.
"""
import argparse
import ctypes
import json
import os
from pathlib import Path
import time


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--link-only', action='store_true')
    parser.add_argument('--graph', choices=('probe', 'batch', 'batch_channels', 'batch_time', 'step', 'step_channels'), default='probe')
    parser.add_argument('--opt', type=int, choices=(0, 1, 2), default=0)
    parser.add_argument('--converted', type=Path)
    parser.add_argument('--jobs', type=int, default=1)
    parser.add_argument('--max-time-per-fc', type=float, default=0.)
    parser.add_argument('--cache-dir', type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    site = os.environ.get('IGO_COMPILER_SITE')
    if site:
        ctypes.CDLL(str(Path(site)/'hbdk4/compiler/_mlir_libs/libhbtl.so'), mode=ctypes.RTLD_GLOBAL)
        if os.environ.get('IGO_EXECUTION_MODE','').startswith('box64'):
            # Box64 does not expose these transitive local dependencies to the
            # Python extension in the same way as glibc. Preload the original
            # SDK files globally in this process; never patch the SDK itself.
            for name in ('libhbmarch_clib.so','libhbdk_numba.so','libHBDKPythonCAPI.so'):
                ctypes.CDLL(str(Path(site)/'hbdk4/compiler/_mlir_libs'/name),mode=ctypes.RTLD_GLOBAL)
    import numpy as np
    from hbdk4.compiler import ir, Module, convert, compile, save, link, load, statistics
    if os.environ.get('IGO_QEMU'):
        import hbdk4.compiler.apis as api
        original_run = api.run_program_redirect_realtime
        def run_x86(command, **kwargs):
            return original_run([os.environ['IGO_QEMU'], '-L', os.environ['IGO_X86_SYSROOT'],
                                 *command], **kwargs)
        api.run_program_redirect_realtime = run_x86
    if args.link_only:
        from hbdk4.compiler.hbm import Hbo
        link([Hbo(hbo_file_name=str(args.output/'model.hbo'))], str(args.output/'model.hbm'))
        print('Linked existing HBO', flush=True)
        return
    from hbdk4.compiler.dialects.func import FuncOp, ReturnOp
    from hbdk4.compiler.ops import hbir
    started = time.monotonic()
    def finish(m):
        # Same compiler statistics API used by the supplied HEAL HbirCompiler.
        # Record placement rather than trusting a successfully exported HBM.
        op_stats = statistics(m)
        (args.output/'operator_statistics.json').write_text(json.dumps(op_stats, indent=2)+'\n')
        print('Compiling nash-m, optimization level '+str(args.opt), flush=True)
        cache = {}
        if args.cache_dir:
            args.cache_dir.mkdir(parents=True, exist_ok=True)
            cache = {'cache_mode':'enable', 'cache_path':str(args.cache_dir.resolve())}
        hbo = compile(m, str(args.output/'model.hbo'), march='nash-m', opt=args.opt, jobs=args.jobs, debug=True,
                      max_time_per_fc=args.max_time_per_fc, progress_bar=True, **cache)
        hbm = link([hbo], str(args.output/'model.hbm'))
        report = {'scope': ('batched kinematics + ordered reference costs; CPU collision and optimizer'
                            if args.graph != 'probe' else 'weighted trajectory-feature reduction only; NOT full IGO'),
                  'model': str(hbm), 'opt': args.opt, 'jobs': args.jobs, 'max_time_per_fc': args.max_time_per_fc,
                  'elapsed_s': time.monotonic()-started,
                  'execution_mode': os.environ.get('IGO_EXECUTION_MODE', 'native'),
                  'converted_source': str(args.converted) if args.converted else None,
                  'cache_directory': str(args.cache_dir) if args.cache_dir else None,
                  'bpu_execution_verified': False}
        (args.output/'compile.json').write_text(json.dumps(report, indent=2)+'\n')
        print(json.dumps(report), flush=True)
    if args.converted:
        finish(load(str(args.converted)))
        return
    module = ir.Module.create()
    tensor = ir.RankedTensorType.get([1, 48, 21, 5], ir.F32Type.get())
    result = ir.RankedTensorType.get([1, 48], ir.F32Type.get())
    with ir.InsertionPoint(module.body):
        fn = FuncOp('igo_cost_probe', ir.FunctionType.get([tensor], [result]))
        with ir.InsertionPoint(fn.add_entry_block()):
            x = fn.entry_block.arguments[0]
            squared = hbir.mul(x, x)
            weighted = hbir.mul(squared, np.array([5., 1., 5., .04, .02], dtype=np.float32))
            total = hbir.reduce_sum(weighted, [2, 3], keepDim=False)
            ReturnOp([total])
    if args.graph != 'probe':
        from batch.graph import build
        module, specs = build(ir, hbir, FuncOp, ReturnOp, stepped=args.graph.startswith('step'),
                              vector_channels=args.graph.endswith('_channels') or args.graph=='batch_time',
                              vector_time=args.graph=='batch_time')
    else:
        specs = [('trajectory_features', [1, 48, 21, 5])]
    m = Module(module, is_export=True)
    for port, (name, _) in zip(m.functions[0].inputs, specs):
        port.name = name
    m.functions[0].outputs[0].name = 'rollout_and_cost' if args.graph != 'probe' else 'costs'
    save(m, str(args.output/'float.bc'))
    print('IGO '+args.graph+' graph created', flush=True)
    m = convert(m, march='nash-m')
    save(m, str(args.output/'converted.bc'))
    (args.output/'converted.mlir').write_text(str(m.module))
    print('Converted to nash-m; compiling', flush=True)
    finish(m)


if __name__ == '__main__':
    main()
