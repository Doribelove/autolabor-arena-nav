#!/usr/bin/env python3
"""Test shared-bias conversion with real FCOS weights, without an accuracy claim."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import shlex
import subprocess
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[2]


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def worker(root):
    from native_tensor import TensorEngine
    job = json.loads((root / 'job.json').read_bytes())
    with TensorEngine(job['library'], root / 'model.hbm', job['model_name'], job['model_sha256']) as engine:
        inputs = [np.zeros(v['shape'], np.float32) for v in engine.metadata['inputs']]
        if len(inputs) != 2 or any(v['type'] != 7 for v in engine.metadata['inputs']):
            raise ValueError('Expected two actual float32 feature-map inputs')
        for _ in range(3):
            engine.infer(inputs)
        output, timing = engine.infer(inputs)
        report = dict(metadata=engine.metadata, outputs=[v.tolist() for v in output], timing=timing)
        if job.get('input_cases'):
            saved = np.load(root / 'inputs.npz')
            cases = {}
            for name in job['input_cases']:
                values = [saved[name + '_' + v['name']] for v in engine.metadata['inputs']]
                actual, duration = engine.infer(values)
                cases[name] = dict(outputs=[v.tolist() for v in actual], timing=duration)
            report['cases'] = cases
    (root / 'result.json').write_text(json.dumps(report, indent=2))


def prepare(output, include_nonzero=False):
    import onnx
    from onnx import helper, numpy_helper, TensorProto
    import onnxruntime as ort
    original = ROOT / 'runtime/fcos_goal_20261108/ptq_v4_1280_v2/export/fcos_selftest6.onnx'
    tensors = {v.name: v for v in onnx.load(str(original)).graph.initializer}
    weight = tensors['model.head.conv_cls.weight']
    bias = tensors['model.head.conv_cls.bias']
    expected_bias = numpy_helper.to_array(bias).copy()
    calibration = output / 'calibration'
    calibration.mkdir()
    for name, amplitude in [('large', 10.), ('small', .1)]:
        (calibration / name).mkdir()
        rng = np.random.RandomState(20261108)
        for i in range(8):
            np.save(calibration / name / ('%02d.npy' % i), rng.normal(0, amplitude, (1, 120, 4, 4)).astype(np.float32))
    jobs = []
    for mode in ['shared', 'unshared'] + (['unshared_all'] if include_nonzero else []):
        path = output / mode
        path.mkdir()
        initializers, nodes = [], []
        for original_value, name in [(weight, 'weight'), (bias, 'bias')]:
            value = copy.deepcopy(original_value); value.name = name; initializers.append(value)
        for index, name in enumerate(['large', 'small']):
            bias_name = 'bias'
            if mode != 'shared' and index:
                value = copy.deepcopy(initializers[1]); value.name = 'bias_small'; initializers.append(value); bias_name = value.name
            weight_name = 'weight'
            if mode == 'unshared_all' and index:
                value = copy.deepcopy(initializers[0]); value.name = 'weight_small'; initializers.append(value); weight_name = value.name
            nodes.append(helper.make_node('Conv', [name, weight_name, bias_name], ['result_' + name],
                name='conv_' + name, kernel_shape=[3, 3], pads=[1, 1, 1, 1]))
        model = helper.make_model(helper.make_graph(nodes, 'shared_bias_probe',
            [helper.make_tensor_value_info(name, TensorProto.FLOAT, [1, 120, 4, 4]) for name in ['large', 'small']],
            [helper.make_tensor_value_info('result_' + name, TensorProto.FLOAT, [1, 6, 4, 4]) for name in ['large', 'small']],
            initializer=initializers), opset_imports=[helper.make_opsetid('', 13)])
        model.ir_version = 8
        graph = path / 'model.onnx'
        onnx.checker.check_model(model); onnx.save(model, str(graph))
        options = ort.SessionOptions(); options.intra_op_num_threads = 1; options.inter_op_num_threads = 1
        session = ort.InferenceSession(str(graph), options, providers=['CPUExecutionProvider'])
        values = session.run(None, {name: np.zeros((1, 120, 4, 4), np.float32) for name in ['large', 'small']})
        for value in values:
            np.testing.assert_array_equal(value, np.broadcast_to(expected_bias[None, :, None, None], value.shape))
        (path / 'verification.json').write_text(json.dumps(dict(passed=True, output_sha256=sha(graph),
            scope='Actual FCOS last-convolution weights; CPU float zero-input output equals original bias in both branches. Eight deterministic synthetic calibration tensors/branch, no GT or accuracy interpretation.')))
        config = dict(model_parameters=dict(onnx_model=str(graph), march='nash-m', working_dir=str(path / 'build'),
            output_model_file_prefix='shared_bias_probe'),
            input_parameters=dict(input_name='large;small', input_shape='1x120x4x4;1x120x4x4',
                input_type_rt='featuremap;featuremap', input_type_train='featuremap;featuremap', input_layout_train='NCHW;NCHW'),
            calibration_parameters=dict(cal_data_dir=str(calibration / 'large') + ';' + str(calibration / 'small'),
                calibration_type='max', per_channel=True),
            compiler_parameters=dict(compile_mode='latency', core_num=1, optimize_level='O0',
                input_source={'large':'ddr', 'small':'ddr'}, jobs=1))
        (path / 'compile.yaml').write_text(json.dumps(config, indent=2))
        jobs.append(path)
    return jobs, expected_bias


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--worker', type=Path)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--include-nonzero', action='store_true')
    parser.add_argument('--reuse-compiles', type=Path)
    args = parser.parse_args()
    if args.worker:
        return worker(args.worker)
    args.output = args.output.resolve()
    args.output.mkdir(parents=True, exist_ok=False)
    started = time.monotonic()
    state = dict(status='preparing', steps=[], scope='Synthetic conversion mechanism probe with real FCOS weights; no accuracy, final tests, ROS, live sensors or production changes.')
    def save(stage):
        state.update(status=stage, elapsed_s=time.monotonic() - started)
        (args.output / 'controller.json').write_text(json.dumps(state, indent=2))
    def run(stage, command):
        save(stage)
        with (args.output / (stage + '.log')).open('w') as log:
            process = subprocess.Popen(list(map(str, command)), cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
            state['active_child'] = dict(pid=process.pid, command=list(map(str, command))); save(stage)
            code = process.wait()
        state['steps'].append(dict(stage=stage, pid=process.pid, returncode=code)); state.pop('active_child', None)
        if code:
            raise RuntimeError(stage + ' returned ' + str(code))
    try:
        jobs, expected_bias = prepare(args.output, args.include_nonzero)
        ssh = ['ssh','-T','-o','BatchMode=yes','-o','ConnectTimeout=5','root@192.168.10.100']
        runtime = json.loads((ROOT / 'runtime/fcos_goal_20261108/binding_optimized2/manifest.json').read_bytes())['board']
        results = {}
        for path in jobs:
            mode = path.name
            reused = args.reuse_compiles / mode if args.reuse_compiles else None
            if reused and reused.is_dir():
                if sha(reused / 'model.onnx') != sha(path / 'model.onnx'):
                    raise ValueError('Reusable compiled toy graph differs')
                for name in ['large', 'small']:
                    for item in (args.output / 'calibration' / name).glob('*.npy'):
                        if sha(item) != sha(args.reuse_compiles / 'calibration' / name / item.name):
                            raise ValueError('Reusable toy calibration differs')
                model = reused / 'build/shared_bias_probe.hbm'
                state.setdefault('reused_compiles', {})[mode] = dict(path=str(reused), model_sha256=sha(model),
                    actual_compile_report_sha256=sha(reused / 'process.json'))
            else:
                run(mode + '_compile', [sys.executable, ROOT / 'tools/fcos_selftest/oe391_run.py', '--engine', 'box64',
                    '--preload-mode', 'full', '--timeout', '900', '--cwd', path, '--report', path / 'process.json', '--',
                    ROOT / 'tools/fcos_selftest/compile_optimized.py', '--config', path / 'compile.yaml', '--verification', path / 'verification.json'])
                model = path / 'build/shared_bias_probe.hbm'
            if not model.is_file() or not model.stat().st_size:
                raise RuntimeError('Toy builder ended without actual HBM')
            board = subprocess.check_output(ssh + ['mktemp -d /map/conbine_navigation/fcos-bias-probe-XXXXXXXX'], text=True).strip()
            if not board.startswith('/map/conbine_navigation/fcos-bias-probe-'):
                raise ValueError('Unexpected private board path')
            job = dict(library=runtime + '/tensor_executor.so', model_sha256=sha(model), model_name='shared_bias_probe')
            if args.include_nonzero:
                job['input_cases'] = ['calibration_00', 'calibration_07']
                arrays = {case + '_' + name: np.load(args.output / 'calibration' / name / filename)
                    for case, filename in [('calibration_00', '00.npy'), ('calibration_07', '07.npy')]
                    for name in ['large', 'small']}
                np.savez_compressed(path / 'inputs.npz', **arrays)
            (path / 'job.json').write_text(json.dumps(job))
            for source, name in [(model, 'model.hbm'), (path / 'job.json','job.json'),
                (Path(__file__),'worker.py'), (ROOT / 'distribution/j6m_bpu_navigation/tools/native_tensor.py','native_tensor.py')]:
                subprocess.run(['scp','-q',str(source),'root@192.168.10.100:' + board + '/' + name], check=True, timeout=60)
            if args.include_nonzero:
                subprocess.run(['scp','-q',str(path / 'inputs.npz'),'root@192.168.10.100:' + board + '/inputs.npz'], check=True, timeout=60)
            command = ['env','LD_LIBRARY_PATH=' + runtime + '/lib:/usr/hobot/lib',
                'PYTHONPATH=' + board + ':/map/robot_j6m_navigation_20260907/bpu_lab_20260905/vendor/python311',
                'OPENBLAS_NUM_THREADS=1','OMP_NUM_THREADS=1','python3',board + '/worker.py','--worker',board]
            run(mode + '_actual_bpu', ssh + [shlex.join(command)])
            subprocess.run(['scp','-q','root@192.168.10.100:' + board + '/result.json',str(path / 'result.json')],check=True,timeout=60)
            measured = json.loads((path / 'result.json').read_bytes())
            arrays = [np.asarray(value) for value in measured['outputs']]
            results[mode] = dict(model_sha256=sha(model), actual_zero_input_mean_per_channel=[value.mean((0,2,3)).tolist() for value in arrays],
                actual_max_abs_bias_error=[float(np.max(np.abs(value - expected_bias[None,:,None,None]))) for value in arrays],
                board_directory=board)
            if args.include_nonzero:
                import onnxruntime as ort
                options = ort.SessionOptions(); options.intra_op_num_threads = 1; options.inter_op_num_threads = 1
                session = ort.InferenceSession(str(path / 'model.onnx'), options, providers=['CPUExecutionProvider'])
                saved = np.load(path / 'inputs.npz')
                cases = {}
                for case, values in measured['cases'].items():
                    expected = session.run(None, {name: saved[case + '_' + name] for name in ['large', 'small']})
                    per_output = {}
                    for spec, raw in zip(measured['metadata']['outputs'], values['outputs']):
                        index = [v.name for v in session.get_outputs()].index(spec['name'])
                        actual, target = np.asarray(raw), expected[index]
                        error = np.sqrt(np.mean((actual - target) ** 2))
                        per_output[spec['name']] = dict(rmse=float(error),
                            normalized_rmse=float(error / max(1e-12, np.sqrt(np.mean(target ** 2)))),
                            max_abs=float(np.max(np.abs(actual - target))))
                    cases[case] = per_output
                results[mode]['actual_nonzero_error'] = cases
        state.update(results=results, expected_bias=expected_bias.tolist())
        save('complete')
        print(json.dumps(results),flush=True)
    except Exception as error:
        state['error'] = repr(error); save('failed'); raise
    finally:
        (args.output / 'source.py').write_bytes(Path(__file__).read_bytes())


if __name__ == '__main__':
    main()
