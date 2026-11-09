#!/usr/bin/env python3
"""Finish a private six-class HBM's metadata/staging/validation workflow.

Waits for the existing compiler report, then invokes the existing tools. Only
fixed validation is scored; production selection, sensors, ROS and final tests
are outside this workflow. It never restarts or terminates the compiler.
"""
import argparse
import datetime
import fcntl
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[2]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--compile-job', type=Path, required=True)
    parser.add_argument('--compiler-pid', type=int, required=True)
    parser.add_argument('--export', type=Path, required=True)
    parser.add_argument('--reference', type=Path, help='Optional previously completed identical ONNX/NV12 float reference')
    parser.add_argument('--transform-report', type=Path, help='Verified computation-preserving compiled-graph transformation relative to export')
    parser.add_argument('--board-root', choices=['/map/conbine_navigation','/tmp'],default='/map/conbine_navigation')
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--candidate', type=Path, required=True)
    parser.add_argument('--validation', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    source = Path(__file__).read_bytes()
    (output/'source.py').write_bytes(source)
    job = args.compile_job.resolve()
    record = dict(status='waiting_for_existing_compiler', compile_job=str(job), compiler_pid=args.compiler_pid,
        source_sha256=hashlib.sha256(source).hexdigest(), steps=[],
        scope='Private HBM metadata/staging and fixed val only; no final-test access, production activation, ROS, sensors or motion.')

    def save(status):
        record.update(status=status, updated=datetime.datetime.now().astimezone().isoformat(timespec='seconds'))
        temporary = output/'controller.tmp'
        temporary.write_text(json.dumps(record, indent=2))
        temporary.replace(output/'controller.json')

    def run(name, command):
        save(name)
        started = time.monotonic()
        print(name, flush=True)
        with (output/(name+'.log')).open('w') as log:
            code = subprocess.run(list(map(str, command)), cwd=ROOT, stdout=log, stderr=subprocess.STDOUT).returncode
        record['steps'].append(dict(name=name,command=list(map(str,command)),returncode=code,elapsed_s=time.monotonic()-started))
        if code:
            raise RuntimeError(name+' returned '+str(code))

    try:
        if args.reference:
            reference = json.loads((args.reference/'comparison.json').read_text())
            if (reference['data_manifest_sha256'] != hashlib.sha256((args.data/'manifest.json').read_bytes()).hexdigest()
                    or reference['annotations_sha256'] != hashlib.sha256((args.data/'instances_val.json').read_bytes()).hexdigest()):
                raise ValueError('Use the exact dataset version of the saved float reference')
        report = job/'process.json'
        if not report.exists():
            process = Path('/proc')/str(args.compiler_pid)
            command = (process/'cmdline').read_bytes().replace(b'\0',b' ').decode()
            if str(job) not in command or 'oe391_run.py' not in command:
                raise ValueError('Expected the existing compiler runner for this job')
            record['compiler_cmdline'] = command
        save('waiting_for_existing_compiler')
        while not report.exists():
            if not (Path('/proc')/str(args.compiler_pid)).exists():
                raise RuntimeError('Compiler ended without its completion report')
            time.sleep(10)
        completion = json.loads(report.read_text())
        record['compile_report_sha256'] = hashlib.sha256(report.read_bytes()).hexdigest()
        if completion['returncode'] != 0:
            raise RuntimeError('Existing compilation returned '+str(completion['returncode']))
        config = json.loads((job/'compile.yaml').read_text())
        model = Path(config['model_parameters']['working_dir'])/(config['model_parameters']['output_model_file_prefix']+'.hbm')
        if not model.is_file() or model.stat().st_size==0:
            raise RuntimeError('Compiler runner ended but no HBM artifact exists; inspect its log rather than treating return0 as a completed model')
        record['hbm_sha256'] = hashlib.sha256(model.read_bytes()).hexdigest()
        info = job/'model_info.json'
        run('inspect_hbm', [sys.executable,ROOT/'tools/fcos_selftest/oe391_run.py','--engine','box64',
            '--preload-mode','minimal','--timeout','180','--cwd',job,'--report',job/'inspect_process.json','--',
            ROOT/'tools/fcos_selftest/inspect_hbm.py','--model',model,'--output',info])
        # Serialize this task's offline board measurements. This file is not
        # consulted by navigation or vehicle control.
        with (ROOT/'runtime/fcos_goal_20261108/offline_board_validation.lock').open('a') as lock:
            save('waiting_for_other_offline_board_validation')
            fcntl.flock(lock, fcntl.LOCK_EX)
            stage_command = [sys.executable,ROOT/'tools/fcos_selftest/stage_fcos_candidate.py',
                '--model',model,'--model-info',info,'--export',args.export.resolve(),
                '--compile-job',job,'--runtime-bundle',ROOT/'runtime/fcos_goal_20261108/binding_optimized2',
                '--preprocess-workers','4','--output',args.candidate.resolve(),'--board-root',args.board_root]
            if args.transform_report:
                stage_command.extend(['--transform-report',args.transform_report.resolve()])
            run('stage_private_candidate', stage_command)
            evaluation_command = [sys.executable,ROOT/'tools/fcos_selftest/evaluate_bpu_saved.py',
                '--profile',args.candidate.resolve()/'candidate_profile.json',
                '--data',args.data.resolve(),'--split','val',
                '--board-root',args.board_root,
                '--float-onnx',args.export.resolve()/'fcos_selftest6.onnx',
                '--output',args.validation.resolve()]
            if args.reference:
                evaluation_command.extend(['--reuse-reference',args.reference.resolve()])
            run('evaluate_fixed_validation', evaluation_command)
        result = json.loads((args.validation/'comparison.json').read_text())
        record['result'] = dict(images=result['images'],ap50_drop=result['ap50_drop'],
            bpu_task_p95_ms=result['bpu_timing_ms']['vendor_infer_ms']['p95'],
            validation_quantization_loss_within_target=all(value is not None and value<=.02 for value in result['ap50_drop'].values()))
        save('completed_private_validation')
        print(json.dumps(record['result']),flush=True)
    except Exception as error:
        record['error'] = repr(error)
        save('failed')
        raise


if __name__ == '__main__':
    main()
