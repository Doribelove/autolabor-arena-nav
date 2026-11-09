#!/usr/bin/env python3
"""Verify calibration batching, quantize and compile the actual trained18-output graph."""
import argparse
import copy
import datetime
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
import onnx
import onnxruntime as ort
import torch

from native_center_aux import FrozenFcosCenterAux
from native_float import build_model, checkpoint_with_metadata
from train_native import ROOT


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def verify_batch(job):
    exported = job / 'export'
    proof = json.loads((exported / 'verification.json').read_bytes())
    if not proof['passed'] or proof['onnx_sha256'] != sha(exported / 'fcos_center6.onnx'):
        raise ValueError('Actual full18 CUDA/ONNX export proof required')
    records = json.loads((job / 'job.json').read_bytes())['calibration']
    base_path = ROOT / 'runtime/fcos_goal_20261108/train_v4_legacy_crops/best.pt'
    aux_path = ROOT / 'runtime/fcos_goal_20261108/train_center_aux_giou/best.pt'
    if sha(base_path) != proof['base_checkpoint_sha256'] or sha(aux_path) != proof['auxiliary_checkpoint_sha256']:
        raise ValueError('Verified selected weights changed')
    state, _ = checkpoint_with_metadata(base_path)
    base = build_model(ROOT / 'runtime/fcos_selftest_20261107/Heal-main').cuda().eval()
    base.load_state_dict(state, strict=True)
    model = FrozenFcosCenterAux(base).cuda().eval()
    model.auxiliary.load_state_dict(torch.load(str(aux_path), map_location='cpu')['state_dict'], strict=True)
    arrays = [np.load(records[index]['file']) for index in [0, 8]]
    graph = copy.deepcopy(onnx.load(str(exported / 'fcos_center6.onnx')))
    # Only this in-memory batch probe changes N. The actual deploy graph and
    # every calibration image/weight remain byte-identical.
    graph.graph.input[0].type.tensor_type.shape.dim[0].dim_value = 2
    for output in graph.graph.output:
        output.type.tensor_type.shape.dim[0].dim_value = 2
    options = ort.SessionOptions()
    options.intra_op_num_threads = 4
    options.inter_op_num_threads = 1
    session = ort.InferenceSession(graph.SerializeToString(), options, providers=['CPUExecutionProvider'])
    inputs = np.concatenate(arrays)
    with torch.no_grad():
        actual = [value.cpu().numpy() for value in model.full_forward(torch.from_numpy(inputs).cuda())]
    expected = session.run(None, {'images_normalized_yuv444': inputs})
    if len(actual) != 18 or len(expected) != 18:
        raise ValueError('Full18 actual output contract required')
    errors = []
    for a, b in zip(actual, expected):
        np.testing.assert_allclose(a, b, atol=.002, rtol=.002)
        errors.append(float(np.max(np.abs(a - b))))
    result = dict(passed=True, output_sha256=proof['onnx_sha256'], export_verification_sha256=sha(exported / 'verification.json'),
        batch_two_actual_checked=True, batch_two_per_output_max_abs=errors,
        input_training_files=[records[index]['file_name'] for index in [0, 8]],
        scope='Actual full18 two-training-input CUDA/ONNX batch control; batch1 graph bytes unchanged. Original24 bilinear rewrites/nearest semantics already checked by export. HMCT skip_optimizer only; calibration and quantization still run.')
    path = job / 'calibration_batch_verification.json'
    path.write_text(json.dumps(result, indent=2))
    return path, result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--job', type=Path, required=True)
    parser.add_argument('--pruned-job', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    torch.set_num_threads(4)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    args.job, args.pruned_job, args.output = args.job.resolve(), args.pruned_job.resolve(), args.output.resolve()
    args.output.mkdir(parents=True, exist_ok=False)
    state = dict(status='batch_verification', steps=[], source_sha256=sha(__file__),
        scope='Actual private18-output export/quantization/compile. No final tests, production switch, live sensors, ROS or motion. Each compiler handle is awaited rather than restarted on slow progress.')
    def save(stage):
        state.update(status=stage, updated=datetime.datetime.now().astimezone().isoformat())
        (args.output / 'controller.json').write_text(json.dumps(state, indent=2))
    def run(name, command):
        save(name)
        started = time.monotonic()
        with (args.output / (name + '.log')).open('w') as log:
            process = subprocess.Popen(list(map(str, command)), cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
            state['active_child'] = dict(pid=process.pid, command=list(map(str, command)))
            save(name)
            code = process.wait()
        state['steps'].append(dict(name=name, pid=process.pid, returncode=code, elapsed_s=time.monotonic() - started))
        state.pop('active_child', None)
        if code:
            raise RuntimeError(name + ' returned ' + str(code))
    runner = ROOT / 'tools/fcos_selftest/oe391_run.py'
    common = [sys.executable, runner, '--engine', 'box64', '--preload-mode', 'full', '--timeout', '28800']
    try:
        save('batch_verification')
        verification, batch = verify_batch(args.job)
        state['actual_batch_control_max_abs'] = max(batch['batch_two_per_output_max_abs'])
        run('quantize_and_initial_build', common + ['--cwd', args.job, '--report', args.job / 'process.json', '--',
            ROOT / 'tools/fcos_selftest/compile_optimized.py', '--config', args.job / 'compile.yaml', '--verification', verification])
        config = json.loads((args.job / 'compile.yaml').read_bytes())
        def artifact(conf):
            return Path(conf['model_parameters']['working_dir']) / (conf['model_parameters']['output_model_file_prefix'] + '.hbm')
        model = artifact(config)
        if not model.is_file() or model.stat().st_size == 0:
            # The original SDK path previously returned0 after rejecting
            # unreachable Shape nodes. Resume only a real saved PTQ, preserving
            # every output ancestor and quantization constant byte-for-byte.
            saved = Path(config['model_parameters']['working_dir']) / (config['model_parameters']['output_model_file_prefix'] + '_ptq_model.onnx')
            if not saved.is_file() or not saved.stat().st_size:
                raise RuntimeError('Initial builder produced neither HBM nor saved PTQ')
            run('prune_unreachable_ptq', [sys.executable, ROOT / 'tools/fcos_selftest/prune_saved_ptq.py',
                '--source-job', args.job, '--output', args.pruned_job])
            config = json.loads((args.pruned_job / 'compile.yaml').read_bytes())
            run('compile_verified_saved_ptq', common + ['--cwd', args.pruned_job, '--report', args.pruned_job / 'process.json', '--',
                ROOT / 'tools/fcos_selftest/compile_saved_ptq.py', '--config', args.pruned_job / 'compile.yaml',
                '--ptq', args.pruned_job / 'fcos_selftest6_pruned_ptq.onnx', '--verification', args.pruned_job / 'verification.json'])
            model = artifact(config)
        if not model.is_file() or model.stat().st_size < 4096:
            raise RuntimeError('No real completed full18 HBM')
        state.update(model=str(model), model_sha256=sha(model), model_bytes=model.stat().st_size)
        save('compiled_awaiting_actual_metadata_and_board')
    except Exception as error:
        state['error'] = repr(error)
        save('failed')
        raise
    finally:
        (args.output / 'source.py').write_bytes(Path(__file__).read_bytes())


if __name__ == '__main__':
    main()
