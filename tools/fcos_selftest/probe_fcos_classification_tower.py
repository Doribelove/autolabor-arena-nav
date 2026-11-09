#!/usr/bin/env python3
"""Locate conversion error in the real five-level classifier, using train inputs."""
import argparse
import copy
import fcntl
import hashlib
import json
from pathlib import Path
import shlex
import subprocess
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
WORK = ROOT / 'runtime/fcos_goal_20261108'
STRIDES = (8, 16, 32, 64, 128)


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def worker(root):
    from native_tensor import TensorEngine
    job = json.loads((root / 'job.json').read_bytes())
    streaming = job.get('input_transport') == 'stdin_stream'
    if not streaming and sha(root / 'inputs.npz') != job['inputs_sha256']:
        raise ValueError('Actual train feature inputs changed')
    saved = None if streaming else np.load(root / 'inputs.npz')
    values, timings = {}, {}
    with TensorEngine(job['library'], root / 'model.hbm', 'fcos_cls_tower', job['model_sha256']) as engine:
        if len(engine.metadata['inputs']) != 5 or len(engine.metadata['outputs']) != 5:
            raise ValueError('Expected full five-scale classifier metadata')
        for case in job['cases']:
            streamed = {}
            if streaming:
                for name in ['fpn_s' + str(s) for s in STRIDES]:
                    record = job['stream'][case + '_' + name]
                    payload = sys.stdin.buffer.read(record['bytes'])
                    if hashlib.sha256(payload).hexdigest() != record['sha256']:
                        raise ValueError('Actual streamed training feature changed')
                    streamed[name] = np.frombuffer(payload, np.float32).reshape(record['shape'])
            inputs = []
            for spec in engine.metadata['inputs']:
                value = streamed[spec['name']] if streaming else saved[case + '_' + spec['name']]
                if list(value.shape) != spec['shape'] or spec['type'] != 7:
                    raise ValueError('Actual feature-map contract differs: ' + str(spec))
                inputs.append(value)
            if case == job['cases'][0]:
                for _ in range(3):
                    engine.infer(inputs)
            outputs, duration = engine.infer(inputs)
            for spec, value in zip(engine.metadata['outputs'], outputs):
                name = spec['name']
                if name not in ['cls_s' + str(s) for s in STRIDES]:
                    raise ValueError('Unexpected actual classifier output: ' + name)
                cells = 1280 // int(name[5:])
                if value.shape == (1, cells, cells, 6):
                    value = value.transpose(0, 3, 1, 2)
                if value.shape != (1, 6, cells, cells) or not np.isfinite(value).all():
                    raise ValueError('Invalid actual classifier tensor')
                values[case + '_' + name] = value
            timings[case] = duration
        metadata = engine.metadata
    np.savez_compressed(root / 'outputs.npz', **values)
    (root / 'result.json').write_text(json.dumps(dict(metadata=metadata, timings=timings,
        model_sha256=job['model_sha256'], outputs_sha256=sha(root / 'outputs.npz')), indent=2))


def extract_classifier(original):
    import onnx
    from onnx import helper
    # Cut immediately before the real first depthwise convolution of each
    # level. All four depthwise/pointwise/BN-folded stages remain in the probe.
    starts = []
    for level in range(5):
        prefix = '/model/head/cls_convs.%d.0/' % level
        starts.append(next(n.input[0] for n in original.graph.node if n.op_type == 'Conv' and n.name.startswith(prefix)))
    producers = {name: i for i, node in enumerate(original.graph.node) for name in node.output}
    parameters = {v.name: v for v in original.graph.initializer}
    wanted, nodes, used_parameters = ['cls_s' + str(s) for s in STRIDES], set(), set()
    while wanted:
        name = wanted.pop()
        if name in starts:
            continue
        if name in parameters:
            used_parameters.add(name)
            continue
        if name not in producers:
            raise ValueError('Unresolved classifier dependency: ' + name)
        index = producers[name]
        if index not in nodes:
            nodes.add(index)
            wanted.extend(original.graph.node[index].input)
    kept = [copy.deepcopy(n) for i, n in enumerate(original.graph.node) if i in nodes]
    names = dict(zip(starts, ['fpn_s' + str(s) for s in STRIDES]))
    for node in kept:
        for i, name in enumerate(node.input):
            node.input[i] = names.get(name, name)
    inputs = [helper.make_tensor_value_info('fpn_s' + str(s), onnx.TensorProto.FLOAT,
        [1, 120, 1280 // s, 1280 // s]) for s in STRIDES]
    outputs = [helper.make_tensor_value_info('cls_s' + str(s), onnx.TensorProto.FLOAT,
        [1, 6, 1280 // s, 1280 // s]) for s in STRIDES]
    model = helper.make_model(helper.make_graph(kept, 'fcos_cls_tower', inputs, outputs,
        initializer=[copy.deepcopy(v) for v in original.graph.initializer if v.name in used_parameters]),
        opset_imports=list(original.opset_import))
    model.ir_version = original.ir_version
    onnx.checker.check_model(model)
    return model


def prepare(output):
    import onnx
    import onnxruntime as ort
    import torch
    from native_float import build_model, checkpoint_with_metadata
    torch.set_num_threads(2)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    parent = WORK / 'ptq_v4_1280_v2'
    source = json.loads((parent / 'job.json').read_bytes())
    records = source['calibration']
    if len(records) != 64 or any(r['split'] != 'train' for r in records):
        raise ValueError('Expected original64 train calibration inputs')
    original_path = parent / 'export/fcos_selftest6.onnx'
    graph = extract_classifier(onnx.load(str(original_path)))
    state, metadata = checkpoint_with_metadata(parent / 'export/checkpoint.pt')
    if metadata['sha256'] != source['export']['checkpoint_sha256']:
        raise ValueError('Original float weights changed')
    model = build_model(ROOT / 'runtime/fcos_selftest_20261107/Heal-main').cuda().eval()
    model.load_state_dict(state, strict=True)
    calibration = output / 'calibration'
    for stride in STRIDES:
        (calibration / ('fpn_s' + str(stride))).mkdir(parents=True)
    cases, expected, lineage = {}, {}, []
    with torch.no_grad():
        for i, row in enumerate(records):
            if sha(row['file']) != row['tensor_sha256']:
                raise ValueError('Original training calibration tensor changed')
            features = model.neck(model.backbone(torch.from_numpy(np.load(row['file'])).cuda()))
            arrays = [v.cpu().numpy() for v in features]
            for stride, value in zip(STRIDES, arrays):
                path = calibration / ('fpn_s' + str(stride)) / ('%02d.npy' % i)
                np.save(path, value)
            if i in [0, 8, 48]:
                case = 'train_%02d' % i
                predictions = model.head(features)[0]
                for stride, feature, prediction in zip(STRIDES, arrays, predictions):
                    cases[case + '_fpn_s' + str(stride)] = feature
                    expected[case + '_cls_s' + str(stride)] = prediction.cpu().numpy()
            lineage.append(dict(index=i, split='train', original_tensor_sha256=row['tensor_sha256'],
                source_file_name=row['file_name'], feature_sha256={str(s):sha(calibration / ('fpn_s' + str(s)) / ('%02d.npy' % i)) for s in STRIDES}))
            if i % 16 == 0:
                print(json.dumps(dict(stage='actual_cuda_train_features', sample=i)), flush=True)
        zeros = [torch.zeros_like(v) for v in features]
        predictions = model.head(zeros)[0]
        for stride, value, prediction in zip(STRIDES, zeros, predictions):
            cases['zero_fpn_s' + str(stride)] = value.cpu().numpy()
            expected['zero_cls_s' + str(stride)] = prediction.cpu().numpy()
    np.savez_compressed(output / 'inputs.npz', **cases)
    np.savez_compressed(output / 'float_outputs.npz', **expected)
    del model, features, predictions
    torch.cuda.empty_cache()
    opts = ort.SessionOptions(); opts.intra_op_num_threads = 2; opts.inter_op_num_threads = 1
    maximum, models = 0., []
    for mode in ['shared', 'unshared']:
        directory = output / mode; directory.mkdir()
        candidate = copy.deepcopy(graph)
        cloned = []
        if mode == 'unshared':
            parameters = {v.name:v for v in candidate.graph.initializer}
            counts = {}
            for node in candidate.graph.node:
                for i, name in enumerate(node.input):
                    if name not in parameters:
                        continue
                    counts[name] = counts.get(name, 0) + 1
                    if counts[name] == 1:
                        continue
                    value = copy.deepcopy(parameters[name])
                    value.name = name + '__private_%d' % counts[name]
                    candidate.graph.initializer.append(value)
                    node.input[i] = value.name
                    cloned.append(dict(source=name, copy=value.name, consumer=node.name))
        path = directory / 'model.onnx'; onnx.checker.check_model(candidate); onnx.save(candidate, str(path))
        session = ort.InferenceSession(str(path), opts, providers=['CPUExecutionProvider'])
        controls = []
        for case in ['zero', 'train_00', 'train_08', 'train_48']:
            actual = session.run(None, {v.name:cases[case + '_' + v.name] for v in session.get_inputs()})
            differences = []
            for spec, value in zip(session.get_outputs(), actual):
                target = expected[case + '_' + spec.name]
                np.testing.assert_allclose(value, target, rtol=2e-5, atol=3e-4)
                differences.append(float(np.max(np.abs(value-target))))
            controls.append(dict(case=case, per_output_cuda_onnx_max_abs=differences))
            maximum = max(maximum, *differences)
        (directory / 'verification.json').write_text(json.dumps(dict(passed=True, output_sha256=sha(path),
            source_onnx_sha256=sha(original_path), actual_cuda_onnx_controls=controls, cloned_parameters=cloned,
            scope='Full real five-level classification tower with original BN-folded weights and four convolution stages. Original64train FPN features, no GT or validation/test fitting.'), indent=2))
        names = ['fpn_s' + str(s) for s in STRIDES]
        config = dict(model_parameters=dict(onnx_model=str(path), march='nash-m', working_dir=str(directory / 'build'), output_model_file_prefix='fcos_cls_tower'),
            input_parameters=dict(input_name=';'.join(names), input_shape=';'.join('1x120x%dx%d' % (1280//s,1280//s) for s in STRIDES),
                input_type_rt=';'.join(['featuremap']*5), input_type_train=';'.join(['featuremap']*5), input_layout_train=';'.join(['NCHW']*5)),
            calibration_parameters=dict(cal_data_dir=';'.join(str(calibration/n) for n in names), calibration_type='max', per_channel=True),
            compiler_parameters=dict(compile_mode='latency', core_num=1, optimize_level='O0', jobs=1, input_source={n:'ddr' for n in names}))
        (directory / 'compile.yaml').write_text(json.dumps(config, indent=2)); models.append(directory)
    (output / 'lineage.json').write_text(json.dumps(dict(source_job_sha256=sha(parent/'job.json'),
        source_onnx_sha256=sha(original_path), checkpoint_sha256=metadata['sha256'], original_train_calibration=lineage,
        actual_cuda_onnx_max_abs=maximum, inputs_sha256=sha(output/'inputs.npz'), expected_sha256=sha(output/'float_outputs.npz')),indent=2))
    return models


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--worker', type=Path)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--resume', action='store_true', help='Resume actual terminal failed upload with already completed compiles')
    args = parser.parse_args()
    if args.worker:
        return worker(args.worker)
    output = args.output.resolve(); output.mkdir(parents=True, exist_ok=args.resume)
    started = time.monotonic()
    state = dict(status='preparing_actual_classification_tower', steps=[],
        scope='Real full classification tower conversion diagnosis, original64train features only. No final tests, production changes, sensors, ROS or vehicle controls.')
    def save(stage):
        state.update(status=stage, elapsed_s=time.monotonic()-started)
        (output/'controller.json').write_text(json.dumps(state,indent=2))
    def run(stage, command, **kwargs):
        state['active_child'] = None; save(stage)
        with (output/(stage+'.log')).open('wb') as log:
            process = subprocess.Popen(list(map(str,command)),cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,**kwargs)
            state['active_child']=dict(pid=process.pid,command=list(map(str,command)));save(stage)
            code=process.wait()
        state['steps'].append(dict(stage=stage,pid=process.pid,returncode=code));state.pop('active_child',None)
        if code:
            raise RuntimeError(stage+' returned '+str(code))
    try:
        previous = None
        if args.resume:
            previous = json.loads((output/'controller.json').read_bytes())
            if previous['status'] != 'failed':raise ValueError('Resume requires an actual terminal failure record')
            lineage = json.loads((output/'lineage.json').read_bytes())
            if sha(output/'inputs.npz') != lineage['inputs_sha256'] or sha(output/'float_outputs.npz') != lineage['expected_sha256']:
                raise ValueError('Original actual training cases changed')
            for row in lineage['original_train_calibration']:
                for stride, digest in row['feature_sha256'].items():
                    if sha(output/'calibration'/('fpn_s'+stride)/('%02d.npy'%row['index'])) != digest:
                        raise ValueError('Original actual calibration features changed')
            models = [output/'shared',output/'unshared']
            state['resumed_terminal_failure_sha256'] = sha(output/'failed_upload_controller.json')
        else:
            models = prepare(output)
        ssh=['ssh','-T','-o','BatchMode=yes','-o','ConnectTimeout=5','root@192.168.10.100']
        manifest=json.loads((WORK/'binding_optimized2/manifest.json').read_bytes())
        library=manifest['board']+'/tensor_executor.so'
        actual_hash=subprocess.check_output(ssh+['sha256sum '+shlex.quote(library)],text=True).split()[0]
        if actual_hash!=manifest['files'][library]:raise ValueError('Pinned board tensor executor changed')
        state['results']={}
        for directory in models:
            mode=directory.name
            if args.resume:
                verification=json.loads((directory/'verification.json').read_bytes())
                completion=json.loads((directory/'process.json').read_bytes())
                if not verification['passed'] or sha(directory/'model.onnx') != verification['output_sha256'] or completion['returncode'] != 0:
                    raise ValueError('Original completed classifier compile differs')
                state.setdefault('reused_actual_compiles',{})[mode]=dict(report_sha256=sha(directory/'process.json'))
            else:
                run(mode+'_compile',[sys.executable,ROOT/'tools/fcos_selftest/oe391_run.py','--engine','box64','--preload-mode','full',
                    '--timeout','7200','--cwd',directory,'--report',directory/'process.json','--',
                    ROOT/'tools/fcos_selftest/compile_optimized.py','--config',directory/'compile.yaml','--verification',directory/'verification.json'])
            model=directory/'build/fcos_cls_tower.hbm'
            if not model.is_file() or not model.stat().st_size:raise RuntimeError('No actual full-tower HBM artifact')
            if previous and mode in previous.get('results',{}):
                measured=json.loads((directory/'result.json').read_bytes())
                if previous['results'][mode]['model_sha256']!=sha(model) or sha(directory/'outputs.npz')!=measured['outputs_sha256']:
                    raise ValueError('Original successful board output changed')
                state['results'][mode]=previous['results'][mode]
                save(mode+'_reused_verified_actual_board_result')
                continue
            with (WORK/'offline_board_validation.lock').open('a') as lock:
                save(mode+'_waiting_offline_board');fcntl.flock(lock,fcntl.LOCK_EX)
                board=subprocess.check_output(ssh+['mktemp -d /map/conbine_navigation/fcos-cls-tower-XXXXXXXX'],text=True).strip()
                if not board.startswith('/map/conbine_navigation/fcos-cls-tower-'):raise ValueError('Unexpected private board path')
                source=np.load(output/'inputs.npz');stream_path=directory/'inputs.f32'
                records={}
                with stream_path.open('wb') as stream:
                    for case in ['zero','train_00','train_08','train_48']:
                        for stride in STRIDES:
                            key=case+'_fpn_s'+str(stride);value=source[key];payload=value.tobytes();stream.write(payload)
                            records[key]=dict(shape=list(value.shape),bytes=len(payload),sha256=hashlib.sha256(payload).hexdigest())
                job=dict(library=library,model_sha256=sha(model),inputs_sha256=sha(output/'inputs.npz'),cases=['zero','train_00','train_08','train_48'],
                    input_transport='stdin_stream',stream=records)
                (directory/'job.json').write_text(json.dumps(job,indent=2))
                for path,name in [(model,'model.hbm'),(directory/'job.json','job.json'),
                    (Path(__file__),'worker.py'),(ROOT/'distribution/j6m_bpu_navigation/tools/native_tensor.py','native_tensor.py')]:
                    subprocess.run(['scp','-q',str(path),'root@192.168.10.100:'+board+'/'+name],check=True,timeout=120)
                command=['env','LD_LIBRARY_PATH='+manifest['board']+'/lib:/usr/hobot/lib',
                    'PYTHONPATH='+board+':/map/robot_j6m_navigation_20260907/bpu_lab_20260905/vendor/python311',
                    'OPENBLAS_NUM_THREADS=1','OMP_NUM_THREADS=1','python3',board+'/worker.py','--worker',board]
                with stream_path.open('rb') as stream:
                    run(mode+'_actual_board',ssh+[shlex.join(command)],stdin=stream)
                for name in ['result.json','outputs.npz']:
                    subprocess.run(['scp','-q','root@192.168.10.100:'+board+'/'+name,str(directory/name)],check=True,timeout=120)
            measured=json.loads((directory/'result.json').read_bytes())
            if sha(directory/'outputs.npz')!=measured['outputs_sha256']:raise ValueError('Actual output transfer mismatch')
            target=np.load(output/'float_outputs.npz');actual=np.load(directory/'outputs.npz');differences={}
            for name in target.files:
                a=actual[name].astype(np.float64);b=target[name].astype(np.float64);delta=a-b
                rmse=float(np.sqrt(np.mean(delta**2)))
                differences[name]=dict(rmse=rmse,normalized_rmse=rmse/max(1e-12,float(np.sqrt(np.mean(b**2)))),
                    cosine=float(np.vdot(a,b)/max(1e-12,np.linalg.norm(a)*np.linalg.norm(b))),
                    mean_bias_per_class=delta.mean((0,2,3)).tolist(),max_abs=float(np.max(np.abs(delta))))
            state['results'][mode]=dict(model_sha256=sha(model),board=board,actual_errors=differences)
            save(mode+'_completed')
        save('complete')
    except Exception as error:
        state['error']=repr(error);save('failed');raise
    finally:
        (output/'source.py').write_bytes(Path(__file__).read_bytes())


if __name__=='__main__':
    main()
