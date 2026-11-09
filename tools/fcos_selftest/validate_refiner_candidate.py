#!/usr/bin/env python3
"""Finish private ROI HBM inspection and conditional classifier validation."""
import argparse
import collections
import copy
import datetime
import fcntl
import hashlib
import json
from pathlib import Path
import re
import shlex
import subprocess
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
NATIVE = Path('/home/slam/robot_ws/.venv/fod_yolo/bin/python3')


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def distribution(values):
    return dict(median=float(np.median(values)), p95=float(np.percentile(values, 95)), maximum=float(max(values)))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--compile-job', type=Path, required=True)
    parser.add_argument('--evaluation', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    job, evaluation, output = args.compile_job.resolve(), args.evaluation.resolve(), args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    (output / 'source.py').write_bytes(Path(__file__).read_bytes())
    state = dict(status='waiting_for_compiler', compile_job=str(job), evaluation=str(evaluation), steps=[])

    def save(status):
        state.update(status=status, updated=datetime.datetime.now().astimezone().isoformat(timespec='seconds'))
        temporary = output / 'controller.tmp'
        temporary.write_text(json.dumps(state, indent=2))
        temporary.replace(output / 'controller.json')

    def run(name, command, **kwargs):
        save(name)
        started = time.monotonic()
        with (output / (name + '.log')).open('wb') as log:
            code = subprocess.run(list(map(str, command)), cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, **kwargs).returncode
        state['steps'].append(dict(name=name, command=list(map(str, command)), returncode=code,
                                  elapsed_s=time.monotonic() - started))
        if code:
            raise RuntimeError(name + ' returned ' + str(code))

    ssh = ['ssh', '-T', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=5', 'root@192.168.10.100']

    def remote(command):
        return subprocess.check_output(ssh + [shlex.join(list(map(str, command)))], text=True, timeout=60)

    try:
        prepared = json.loads((evaluation / 'evaluation.json').read_bytes())
        source = json.loads((job / 'job.json').read_bytes())
        if prepared['model_checkpoint_sha256'] != source['checkpoint_sha256']:
            raise ValueError('HBM source/floating ROI reference differ')
        if sha(evaluation / 'inputs.nv12') != prepared['nv12_sha256'] or sha(evaluation / 'float_predictions.json') != prepared['float_predictions_sha256']:
            raise ValueError('Prepared ROI input/reference changed')
        save('waiting_for_compiler')
        deadline = time.monotonic() + 30000
        while not (job / 'process.json').exists():
            if time.monotonic() > deadline:
                raise TimeoutError('No existing compiler completion report')
            time.sleep(10)
        completion = json.loads((job / 'process.json').read_bytes())
        state['compile_report_sha256'] = sha(job / 'process.json')
        if completion['returncode'] != 0:
            raise RuntimeError('Existing compiler returned ' + str(completion['returncode']))
        config = json.loads((job / 'compile.yaml').read_bytes())
        proof = json.loads((job / 'export/verification.json').read_bytes())
        if (not proof['passed'] or proof['output_sha256'] != source['onnx_sha256']
                or sha(config['model_parameters']['onnx_model']) != source['onnx_sha256']
                or sha(job / 'export/checkpoint.pt') != source['checkpoint_sha256']):
            raise ValueError('Compiled model/export source lineage differs')
        model = Path(config['model_parameters']['working_dir']) / (config['model_parameters']['output_model_file_prefix'] + '.hbm')
        info_path = job / 'model_info.json'
        run('inspect_hbm', [sys.executable, ROOT / 'tools/fcos_selftest/oe391_run.py', '--engine', 'box64',
            '--preload-mode', 'minimal', '--timeout', '180', '--cwd', job,
            '--report', job / 'inspect_process.json', '--', ROOT / 'tools/fcos_selftest/inspect_hbm.py',
            '--model', model, '--output', info_path])
        info = json.loads(info_path.read_bytes())
        if info['march'] != 'nash-m' or info['sha256'] != sha(model) or len(info['graphs']) != 1:
            raise ValueError('Actual HBM identity/target differs')
        graph = info['graphs'][0]
        if graph['device_counts'] != {'Bpu': 1}:
            raise ValueError('Expected all ROI network operations in one BPU subnet')
        if len(graph['inputs']) != 2 or len(graph['outputs']) != 1 or np.prod(graph['outputs'][0]['shape']) != 3:
            raise ValueError('Actual HBM classifier input/output contract differs')
        library = json.loads((ROOT / 'runtime/fcos_goal_20261108/binding_optimized2/manifest.json').read_bytes())
        board_library = library['board']
        if not re.fullmatch('/map/conbine_navigation/fcos-binding-[A-Za-z0-9]+', board_library):
            raise ValueError('Unexpected private runtime directory')
        runtime_files = {name: digest for name, digest in library['files'].items()
                         if name.startswith(board_library + '/lib/') or name == board_library + '/tensor_executor.so'}
        with (ROOT / 'runtime/fcos_goal_20261108/offline_board_validation.lock').open('a') as lock:
            save('waiting_for_offline_board')
            fcntl.flock(lock, fcntl.LOCK_EX)
            actual = remote(['sha256sum', *runtime_files])
            if {line.split()[1]: line.split()[0] for line in actual.splitlines()} != runtime_files:
                raise ValueError('Pinned board execution library changed')
            board = remote(['mktemp', '-d', '/map/conbine_navigation/fcos-refiner-XXXXXXXX']).strip()
            if not re.fullmatch('/map/conbine_navigation/fcos-refiner-[A-Za-z0-9]+', board):
                raise ValueError('Unexpected private model directory')
            deployment = dict(model=board + '/model.hbm', model_sha256=info['sha256'], model_name=graph['name'],
                library=board_library + '/tensor_executor.so', runtime_library_path=board_library + '/lib')
            device_job = dict(deployment=deployment, input_size=prepared['input_size'], rows=prepared['rows'])
            (output / 'job.json').write_text(json.dumps(device_job))
            files = [(model, 'model.hbm'), (output / 'job.json', 'job.json'),
                (ROOT / 'distribution/j6m_bpu_navigation/tools/native_tensor.py', 'native_tensor.py'),
                (ROOT / 'tools/fcos_selftest/refiner_board_worker.py', 'worker.py')]
            for path, name in files:
                run('upload_' + name.replace('.', '_'), ['scp', '-q', path, 'root@192.168.10.100:' + board + '/' + name], timeout=60)
            uploaded = remote(['sha256sum', *[board + '/' + name for _, name in files]])
            expected = {board + '/' + name: sha(path) for path, name in files}
            if {line.split()[1]: line.split()[0] for line in uploaded.splitlines()} != expected:
                raise ValueError('Uploaded model/evaluator identities differ')
            state.update(board_directory=board, deployment=deployment, uploaded_sha256=expected)
            command = ['env', 'LD_LIBRARY_PATH=' + deployment['runtime_library_path'] + ':/usr/hobot/lib',
                'PYTHONPATH=' + board + ':/map/robot_j6m_navigation_20260907/bpu_lab_20260905/vendor/python311',
                'OPENBLAS_NUM_THREADS=1', 'OMP_NUM_THREADS=1', 'PYTHONDONTWRITEBYTECODE=1',
                'python3', board + '/worker.py', '--root', board]
            with (evaluation / 'inputs.nv12').open('rb') as stream:
                run('actual_bpu_roi_inference', ssh + [shlex.join(command)], stdin=stream, timeout=3600)
            run('download_results', ['scp', '-q', 'root@192.168.10.100:' + board + '/bpu_results.json', output / 'bpu_results.json'], timeout=60)
        result = json.loads((output / 'bpu_results.json').read_bytes())
        if result['model_sha256'] != info['sha256'] or len(result['outputs']) != len(prepared['rows']) or len(result['timings']) != len(prepared['rows']):
            raise ValueError('Incomplete or mismatched actual BPU results')
        original = json.loads((evaluation / 'float_predictions.json').read_bytes())
        refined = copy.deepcopy(original)
        error, agreements, per_image_ms = [], [], collections.defaultdict(float)
        seen = set()
        for row, value, timing in zip(prepared['rows'], result['outputs'], result['timings']):
            identity = row['image_index'], row['proposal_index']
            if identity in seen:
                raise ValueError('Repeated evaluation ROI')
            seen.add(identity)
            probability = np.asarray(value['probabilities'])
            if probability.shape != (3,) or not np.isfinite(probability).all():
                raise ValueError('Invalid actual classifier probability')
            target = refined[identity[0]][identity[1]]
            target['confidence'] = row['original_confidence'] * float(probability[row['class_id']])
            target['refiner_probabilities'] = probability.tolist()
            target['refiner_logits'] = value['logits']
            error.append(float(np.abs(probability - row['float_probabilities']).max()))
            agreements.append(int(probability.argmax()) == int(np.argmax(row['float_probabilities'])))
            per_image_ms[identity[0]] += timing['vendor_infer_ms']
        if any([p for p in a if p['class_id'] not in [0, 1]] != [p for p in b if p['class_id'] not in [0, 1]]
               for a, b in zip(original, refined)):
            raise ValueError('Other four classes changed')
        (output / 'predictions.json').write_text(json.dumps(refined))
        env = dict(__import__('os').environ)
        env['PYTHONPATH'] = str(ROOT / 'runtime/fcos_selftest_20261107/python') + ':' + str(ROOT / 'tools/fcos_selftest')
        run('coco_actual_bpu', [NATIVE, ROOT / 'tools/fcos_selftest/audit_operating_points.py',
            '--annotations', evaluation / 'instances_val.json', '--predictions', output / 'predictions.json',
            '--output', output / 'coco.json'], env=env)
        baseline = json.loads((Path(prepared['float_reference']) / 'coco.json').read_bytes())
        measured = json.loads((output / 'coco.json').read_bytes())
        if (baseline['annotation_sha256'] != prepared['annotations_sha256']
                or measured['annotation_sha256'] != prepared['annotations_sha256']
                or baseline['prediction_sha256'] != prepared['float_predictions_sha256']):
            raise ValueError('COCO float/BPU reference identities differ')
        report = dict(images=prepared['images'], rois=len(prepared['rows']), model_sha256=info['sha256'],
            compiled_device_counts=graph['device_counts'], actual_metadata=result['actual_metadata'],
            float_ap50={name: row['coco_ap50'] for name, row in baseline['per_class'].items()},
            bpu_ap50={name: row['coco_ap50'] for name, row in measured['per_class'].items()},
            ap50_drop={name: row['coco_ap50'] - measured['per_class'][name]['coco_ap50'] for name, row in baseline['per_class'].items()},
            probability_max_error=distribution(error), argmax_agreement_fraction=float(np.mean(agreements)),
            per_roi_vendor_infer_ms=distribution([row['vendor_infer_ms'] for row in result['timings']]),
            per_image_sum_classifier_vendor_ms=distribution([per_image_ms[i] for i in range(prepared['images'])]),
            other_four_predictions_exactly_unchanged=True,
            input_sha256=prepared['nv12_sha256'], evaluation_report_sha256=sha(evaluation / 'evaluation.json'),
            scope='Classifier quantization only, on fixed float-FCOS-v4 proposals. Other four classes remain original float detector results. Not an all-BPU detector/refiner cascade, four-view throughput, capture-to-map latency, final-test or vehicle accuracy acceptance.')
        (output / 'comparison.json').write_text(json.dumps(report, indent=2))
        state['result'] = {key: report[key] for key in ['images', 'rois', 'ap50_drop', 'per_roi_vendor_infer_ms', 'per_image_sum_classifier_vendor_ms']}
        save('completed_conditional_classifier_validation')
        print(json.dumps(state['result']), flush=True)
    except Exception as error:
        state['error'] = repr(error)
        save('failed')
        raise


if __name__ == '__main__':
    main()
