#!/usr/bin/env python3
"""Compare actual BPU tensors with explicit float input-normalization hypotheses."""
import argparse
import hashlib
import json
from pathlib import Path
import shlex
import subprocess
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[2]


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def worker(root):
    from fcos_tensor import ResidentFcosTensor
    job = json.loads((root / 'job.json').read_bytes())
    d = job['deployment']
    if sha(d['library']) != d['library_sha256']:
        raise ValueError('Pinned tensor executor changed')
    result, timings = {}, []
    with ResidentFcosTensor(d['library'], d['model'], d['model_name'], d['model_sha256'], 6) as engine:
        for i, row in enumerate(job['rows']):
            payload = sys.stdin.buffer.read(job['size'] ** 2 * 3 // 2)
            if hashlib.sha256(payload).hexdigest() != row['nv12_sha256']:
                raise ValueError('Diagnostic input bytes changed')
            for _ in range(3 if i == 0 else 0):
                engine.infer(payload)
            values, timing = engine.infer(payload)
            for j, value in enumerate(values):
                result['r%03d_o%02d' % (i, j)] = value
            timings.append(timing)
        metadata = engine.metadata
    np.savez_compressed(root / 'actual_outputs.npz', **result)
    (root / 'actual_metadata.json').write_text(json.dumps(dict(metadata=metadata, timings=timings), indent=2))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--worker', type=Path)
    parser.add_argument('--profile', type=Path)
    parser.add_argument('--evaluation', type=Path)
    parser.add_argument('--onnx', type=Path)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if args.worker:
        return worker(args.worker)
    import onnxruntime as ort
    args.output.mkdir(parents=True, exist_ok=False)
    profile = json.loads(args.profile.read_bytes())
    previous = json.loads((args.evaluation / 'job.json').read_bytes())
    size = profile['deployment']['input_size']
    rows = [dict(previous['images'][i], image_index=i) for i in [0, 120]]
    payloads = []
    with (args.evaluation / 'inputs.nv12').open('rb') as source:
        for row in rows:
            source.seek(row['image_index'] * size * size * 3 // 2)
            payload = source.read(size * size * 3 // 2)
            if hashlib.sha256(payload).hexdigest() != row['nv12_sha256']:
                raise ValueError('Actual previously evaluated NV12 changed')
            payloads.append(payload)
    ssh = ['ssh', '-T', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=5', 'root@192.168.10.100']
    board = subprocess.check_output(ssh + ['mktemp -d /map/conbine_navigation/fcos-input-diag-XXXXXXXX'], text=True).strip()
    if not board.startswith('/map/conbine_navigation/fcos-input-diag-') or '/' in board.rsplit('-', 1)[-1]:
        raise ValueError('Unexpected private board diagnostic path')
    job = dict(deployment=profile['deployment'], size=size, rows=rows)
    (args.output / 'job.json').write_text(json.dumps(job, indent=2))
    files = [(Path(__file__), 'worker.py'), (args.output / 'job.json', 'job.json'),
        (ROOT / 'distribution/j6m_bpu_navigation/tools/native_tensor.py', 'native_tensor.py'),
        (ROOT / 'distribution/j6m_bpu_navigation/surround/fcos_tensor.py', 'fcos_tensor.py')]
    for path, name in files:
        subprocess.run(['scp', '-q', str(path), 'root@192.168.10.100:' + board + '/' + name], check=True, timeout=60)
    command = ['env', 'LD_LIBRARY_PATH=' + profile['deployment']['runtime_library_path'] + ':/usr/hobot/lib',
        'PYTHONPATH=' + board + ':/map/robot_j6m_navigation_20260907/bpu_lab_20260905/vendor/python311',
        'OPENBLAS_NUM_THREADS=1', 'OMP_NUM_THREADS=1', 'PYTHONDONTWRITEBYTECODE=1', 'python3', board + '/worker.py', '--worker', board]
    with (args.output / 'worker.log').open('wb') as log:
        subprocess.run(ssh + [shlex.join(command)], input=b''.join(payloads), stdout=log,
            stderr=subprocess.STDOUT, check=True, timeout=120)
    for name in ['actual_outputs.npz', 'actual_metadata.json']:
        subprocess.run(['scp', '-q', 'root@192.168.10.100:' + board + '/' + name, str(args.output / name)], check=True, timeout=60)
    actual = np.load(args.output / 'actual_outputs.npz')
    options = ort.SessionOptions()
    options.intra_op_num_threads = 4
    options.inter_op_num_threads = 1
    session = ort.InferenceSession(str(args.onnx), options, providers=['CPUExecutionProvider'])
    records = []
    for i, (row, payload) in enumerate(zip(rows, payloads)):
        data = np.frombuffer(payload, np.uint8)
        count = size * size
        y = data[:count].reshape(size, size)
        uv = data[count:].reshape(size // 2, size // 2, 2)
        raw = np.stack([y, uv[:, :, 0].repeat(2, 0).repeat(2, 1), uv[:, :, 1].repeat(2, 0).repeat(2, 1)])[None].astype(np.float32)
        variants = dict(correct_normalized=(raw - 128.) / 128.,
            double_normalized=((raw - 128.) / 128. - 128.) / 128.,
            unnormalized=raw, mean_only=raw - 128., scale_only=raw / 128.)
        record = dict(file_name=row['file_name'], image_index=row['image_index'], variants={})
        for name, value in variants.items():
            expected = session.run(None, {session.get_inputs()[0].name: value})
            errors = []
            for j, result in enumerate(expected):
                a, b = actual['r%03d_o%02d' % (i, j)].astype(np.float64), result[0].astype(np.float64)
                aa, bb = a.flatten(), b.flatten()
                error = dict(output=session.get_outputs()[j].name,
                    cosine=float(np.dot(aa, bb) / max(1e-12, np.linalg.norm(aa) * np.linalg.norm(bb))),
                    rmse=float(np.sqrt(np.mean((a - b) ** 2))), max_abs=float(np.max(np.abs(a - b))))
                if j < 5:
                    error.update(bpu_channel_mean=a.mean((1, 2)).tolist(), float_channel_mean=b.mean((1, 2)).tolist())
                errors.append(error)
            record['variants'][name] = errors
            print(json.dumps(dict(file=row['file_name'], variant=name, cls_s8_cosine=errors[0]['cosine'],
                cls_s8_rmse=errors[0]['rmse'])), flush=True)
        records.append(record)
    report = dict(records=records, model_sha256=profile['deployment']['model_sha256'], onnx_sha256=sha(args.onnx),
        actual_outputs_sha256=sha(args.output / 'actual_outputs.npz'), board_directory=board, source_sha256=sha(__file__),
        scope='Two fixed-val saved-input actual BPU tensors vs five explicit float input hypotheses. Diagnostic only, no final tests, labels, training, production preprocessing changes or vehicle operation.')
    (args.output / 'comparison.json').write_text(json.dumps(report, indent=2))
    (args.output / 'source.py').write_bytes(Path(__file__).read_bytes())


if __name__ == '__main__':
    main()
