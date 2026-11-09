#!/usr/bin/env python3
"""Inspect the real six-way HBM, stream saved inputs and audit classifier PTQ."""
import argparse
import copy
import datetime
import fcntl
import hashlib
import gzip
import json
from pathlib import Path
import re
import shlex
import subprocess
import sys
import time

import numpy as np

from fit_six_class_refiner import unique_objects
from train_native import ROOT, CLASSES


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def distribution(values):
    return dict(median=float(np.median(values)), p95=float(np.percentile(values, 95)), maximum=float(max(values)))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--compile-job', type=Path, required=True)
    parser.add_argument('--evaluation', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--compile-unit', default='autolabor-fcos-six-residual-compile.service')
    parser.add_argument('--reuse-deployment', type=Path, help='Reuse the matching uploaded HBM from a terminal failed validation')
    parser.add_argument('--board-root',choices=['/map/conbine_navigation','/tmp'],default='/map/conbine_navigation')
    args = parser.parse_args()
    job, evaluation, output = args.compile_job.resolve(), args.evaluation.resolve(), args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    (output / 'source.py').write_bytes(Path(__file__).read_bytes())
    state = dict(status='waiting_for_real_compiler', steps=[])
    def save(status):
        state.update(status=status, updated=datetime.datetime.now().astimezone().isoformat())
        (output / 'controller.json').write_text(json.dumps(state, indent=2))
    def wait_unit(unit):
        while True:
            query = subprocess.check_output(['systemctl', '--user', 'show', unit, '-p', 'ActiveState', '-p', 'MainPID', '-p', 'ExecMainStatus'], text=True)
            value = dict(line.split('=', 1) for line in query.splitlines())
            state['observed_unit'] = dict(name=unit, **value)
            save(state['status'])
            if value['ActiveState'] not in ['active', 'activating', 'deactivating']:
                if value['ExecMainStatus'] != '0':
                    raise RuntimeError(unit + ' ended with status ' + value['ExecMainStatus'])
                return
            time.sleep(15)
    def run(name, command, **kwargs):
        save(name)
        started = time.monotonic()
        with (output / (name + '.log')).open('wb') as log:
            result = subprocess.run(list(map(str, command)), cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, **kwargs)
        state['steps'].append(dict(name=name, command=list(map(str, command)), returncode=result.returncode, elapsed_s=time.monotonic() - started))
        if result.returncode:
            raise RuntimeError(name + ' returned ' + str(result.returncode))
    ssh = ['ssh', '-T', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=5', 'root@192.168.10.100']
    def remote(command):
        return subprocess.check_output(ssh + [shlex.join(list(map(str, command)))], text=True, timeout=60)
    try:
        save('waiting_for_real_compiler')
        wait_unit(args.compile_unit)
        completion = json.loads((job / 'process.json').read_bytes())
        if completion['returncode'] != 0:
            raise RuntimeError('Actual compiler returned ' + str(completion['returncode']))
        config = json.loads((job / 'compile.yaml').read_bytes())
        state['compile_config_sha256'] = sha(job / 'compile.yaml')
        if (job / 'precision_recipe.json').exists():
            state['precision_recipe_sha256'] = sha(job / 'precision_recipe.json')
        model = Path(config['model_parameters']['working_dir']) / (config['model_parameters']['output_model_file_prefix'] + '.hbm')
        if not model.is_file() or model.stat().st_size < 4096:
            raise RuntimeError('Compiler ended without an actual nonempty HBM')
        source = json.loads((job / 'job.json').read_bytes())
        proof = json.loads((job / 'export/verification.json').read_bytes())
        if (not proof['passed'] or proof['onnx_sha256'] != source['onnx_sha256']
                or sha(config['model_parameters']['onnx_model']) != source['onnx_sha256']
                or sha(job / 'export/full_float_model.pt') != source['checkpoint_sha256']):
            raise ValueError('Actual compiled six-way source lineage differs')
        save('waiting_for_prepared_inputs')
        wait_unit('autolabor-fcos-six-board-inputs.service')
        prepared = json.loads((evaluation / 'evaluation.json').read_bytes())
        if (not prepared['prepared'] or prepared['model_checkpoint_sha256'] != source['checkpoint_sha256']
                or prepared['compile_job_sha256'] != sha(job / 'job.json')
                or sha(evaluation / 'inputs.nv12') != prepared['nv12_sha256']
                or sha(evaluation / 'source_proposals.json') != prepared['source_proposals_sha256']):
            raise ValueError('Actual classifier stream/source identities differ')
        info_path = job / 'model_info.json'
        run('inspect_hbm', [sys.executable, ROOT / 'tools/fcos_selftest/oe391_run.py', '--engine', 'box64', '--preload-mode', 'minimal',
            '--timeout', '180', '--cwd', job, '--report', job / 'inspect_process.json', '--',
            ROOT / 'tools/fcos_selftest/inspect_hbm.py', '--model', model, '--output', info_path])
        info = json.loads(info_path.read_bytes())
        if info['march'] != 'nash-m' or info['sha256'] != sha(model) or len(info['graphs']) != 1:
            raise ValueError('Actual HBM identity/target differs')
        graph = info['graphs'][0]
        if graph['device_counts'] != {'Bpu': 1}:
            raise ValueError('Classifier learned operations are not all in one BPU subnet')
        if len(graph['inputs']) != 2 or len(graph['outputs']) != 1 or np.prod(graph['outputs'][0]['shape']) != 6:
            raise ValueError('Actual six-logit HBM I/O differs')
        runtime = json.loads((ROOT / 'runtime/fcos_goal_20261108/binding_optimized2/manifest.json').read_bytes())
        board_runtime = runtime['board']
        if not re.fullmatch('/map/conbine_navigation/fcos-binding-[A-Za-z0-9]+', board_runtime):
            raise ValueError('Unexpected private execution library path')
        runtime_files = {name: digest for name, digest in runtime['files'].items()
            if name.startswith(board_runtime + '/lib/') or name == board_runtime + '/tensor_executor.so'}
        with (ROOT / 'runtime/fcos_goal_20261108/offline_board_validation.lock').open('a') as lock:
            save('waiting_for_offline_board')
            fcntl.flock(lock, fcntl.LOCK_EX)
            actual = remote(['sha256sum', *runtime_files])
            if {line.split()[1]: line.split()[0] for line in actual.splitlines()} != runtime_files:
                raise ValueError('Actual pinned board libraries changed')
            previous = None
            if args.reuse_deployment:
                previous = json.loads(args.reuse_deployment.read_bytes())
                if previous.get('status')!='failed' or previous.get('deployment',{}).get('model_sha256')!=info['sha256']:
                    raise ValueError('Recovery needs a terminal failed validation of the identical uploaded HBM')
                board = previous['board_directory']
                if remote(['sha256sum',board+'/model.hbm']).split()[0]!=info['sha256']:
                    raise ValueError('Existing actual board HBM changed')
                state['reused_deployment_controller_sha256']=sha(args.reuse_deployment)
            else:
                board = remote(['mktemp', '-d', args.board_root+'/fcos-six-roi-XXXXXXXX']).strip()
            if not re.fullmatch('(?:/map/conbine_navigation|/tmp)/fcos-six-roi-[A-Za-z0-9]+', board):
                raise ValueError('Unexpected private model path')
            deployment = dict(model=board + '/model.hbm', model_name=graph['name'], model_sha256=info['sha256'],
                library=board_runtime + '/tensor_executor.so', runtime_library_path=board_runtime + '/lib')
            (output / 'job.json').write_text(json.dumps(dict(deployment=deployment, input_size=224,
                rows=[dict(nv12_sha256=row['nv12_sha256']) for row in prepared['rows']],
                prepared_evaluation_sha256=sha(evaluation/'evaluation.json'), input_rows_compact=True,result_encoding='gzip')))
            uploads = [(output / 'job.json', 'job.json'),
                (ROOT / 'distribution/j6m_bpu_navigation/tools/native_tensor.py', 'native_tensor.py'),
                (ROOT / 'tools/fcos_selftest/six_refiner_board_worker.py', 'worker.py')]
            if previous is None:uploads.insert(0,(model,'model.hbm'))
            for path, name in uploads:
                run('upload_' + name.replace('.', '_'), ['scp', '-q', path, 'root@192.168.10.100:' + board + '/' + name], timeout=60)
            uploaded = remote(['sha256sum', *[board + '/' + name for _, name in uploads]])
            expected = {board + '/' + name: sha(path) for path, name in uploads}
            if {line.split()[1]: line.split()[0] for line in uploaded.splitlines()} != expected:
                raise ValueError('Uploaded private model/worker identities differ')
            state.update(board_directory=board, deployment=deployment, uploaded_sha256=expected)
            command = ['env', 'LD_LIBRARY_PATH=' + deployment['runtime_library_path'] + ':/usr/hobot/lib',
                'PYTHONPATH=' + board + ':/map/robot_j6m_navigation_20260907/bpu_lab_20260905/vendor/python311'
                + ':/map/j6m-dev-b/vision-bpu/conversion_runs/20261019_j4liv6zx/deps',
                'OPENBLAS_NUM_THREADS=1', 'OMP_NUM_THREADS=1', 'PYTHONDONTWRITEBYTECODE=1',
                'python3', board + '/worker.py', '--root', board]
            with (evaluation / 'inputs.nv12').open('rb') as stream:
                run('actual_bpu_inference', ssh + [shlex.join(command)], stdin=stream, timeout=3600)
            run('download_results', ['scp', '-q', 'root@192.168.10.100:' + board + '/bpu_results.json.gz', output / 'bpu_results.json.gz'], timeout=60)
            with gzip.open(output/'bpu_results.json.gz','rt',encoding='utf-8') as stream:
                decoded=json.load(stream)
            (output/'bpu_results.json').write_text(json.dumps(decoded,separators=(',',':')))
        result = json.loads((output / 'bpu_results.json').read_bytes())
        if result['model_sha256'] != info['sha256'] or len(result['outputs']) != len(prepared['rows']) or len(result['timings']) != len(prepared['rows']):
            raise ValueError('Incomplete or mismatched actual BPU results')
        predictions = json.loads((evaluation / 'source_proposals.json').read_bytes())
        for image in predictions:
            for value in image:
                value['confidence'] = 0.
        errors, agreement, per_image, seen = [], [], np.zeros(prepared['images']), set()
        for row, values, timing in zip(prepared['rows'], result['outputs'], result['timings']):
            identity = row['image_index'], row['proposal_index']
            if identity in seen:
                raise ValueError('Repeated actual inference row')
            seen.add(identity)
            probability = np.asarray(values['probabilities'])
            if probability.shape != (6,) or not np.isfinite(probability).all() or abs(probability.sum() - 1) > 1e-5:
                raise ValueError('Invalid actual six-way probability')
            category = int(probability.argmax())
            value = predictions[identity[0]][identity[1]]
            if value['bbox_original'] != row['bbox_original']:
                raise ValueError('Source proposal geometry changed')
            value.update(detector_class_id=row['original_class_id'], detector_confidence=row['original_confidence'],
                class_id=category, class_name=CLASSES[category], is_trash=category != 5,
                six_class_probabilities=probability.tolist(), confidence=float(row['original_confidence'] * probability[category]))
            errors.append(float(np.max(np.abs(probability - row['float_probabilities']))))
            agreement.append(category == int(np.argmax(row['float_probabilities'])))
            per_image[identity[0]] += timing['vendor_infer_ms']
        predictions = [unique_objects(image) for image in predictions]
        (output / 'predictions.json').write_text(json.dumps(predictions))
        run('coco_actual_bpu', [sys.executable, ROOT / 'tools/fcos_selftest/audit_operating_points.py',
            '--annotations', evaluation / 'instances_val.json', '--predictions', output / 'predictions.json', '--output', output / 'coco.json'])
        baseline = json.loads((evaluation / 'float_coco.json').read_bytes())
        measured = json.loads((output / 'coco.json').read_bytes())
        if (baseline['annotation_sha256'] != prepared['annotations_sha256'] or measured['annotation_sha256'] != prepared['annotations_sha256']
                or baseline['prediction_sha256'] != prepared['float_predictions_sha256']):
            raise ValueError('Actual float/BPU COCO identities differ')
        report = dict(images=prepared['images'], rois=len(seen), model_sha256=info['sha256'],
            compiled_device_counts=graph['device_counts'], actual_metadata=result['actual_metadata'],
            float_ap50={name: value['coco_ap50'] for name, value in baseline['per_class'].items()},
            bpu_ap50={name: value['coco_ap50'] for name, value in measured['per_class'].items()},
            ap50_drop={name: value['coco_ap50'] - measured['per_class'][name]['coco_ap50'] for name, value in baseline['per_class'].items()},
            probability_error=distribution(errors), argmax_agreement=float(np.mean(agreement)),
            per_roi_vendor_infer_ms=distribution([row['vendor_infer_ms'] for row in result['timings']]),
            per_image_sum_vendor_ms=distribution(per_image), input_sha256=prepared['nv12_sha256'],
            scope='Six-classifier quantization on fixed floating FCOS/auxiliary proposals, all six labels reclassified. BPU CNN/pool/linear+residual head verified by actual HBM. Not whole-pipeline BPU precision, four-view throughput, capture/map latency, final-test or vehicle accuracy acceptance.')
        (output / 'comparison.json').write_text(json.dumps(report, indent=2))
        state['result'] = report
        save('completed_classifier_only_validation')
        print(json.dumps({name: report[name] for name in ['rois', 'ap50_drop', 'per_roi_vendor_infer_ms']}), flush=True)
    except Exception as error:
        state['error'] = repr(error)
        save('failed')
        raise


if __name__ == '__main__':
    main()
