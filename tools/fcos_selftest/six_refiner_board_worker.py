#!/usr/bin/env python3
"""Six-logit actual J6M inference on a private saved-input NV12 stream."""
import argparse
import hashlib
import gzip
import json
from pathlib import Path
import sys

import numpy as np
from native_tensor import TensorEngine


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--root', type=Path, required=True)
    args = parser.parse_args()
    job = json.loads((args.root / 'job.json').read_bytes())
    deployment, size = job['deployment'], job['input_size']
    outputs, timings = [], []
    with TensorEngine(deployment['library'], deployment['model'], deployment['model_name'], deployment['model_sha256']) as engine:
        metadata = engine.metadata
        if len(metadata['inputs']) != 2 or len(metadata['outputs']) != 1 or np.prod(metadata['outputs'][0]['shape']) != 6:
            raise ValueError('Expected actual NV12 inputs and six-logit output')
        ys = [i for i, spec in enumerate(metadata['inputs']) if spec['shape'] == [1, size, size, 1] and spec['type'] == 3]
        if len(ys) != 1:
            raise ValueError('Actual Y-plane identity missing')
        y_index, uv_index = ys[0], 1 - ys[0]
        if metadata['inputs'][uv_index]['shape'] != [1, size // 2, size // 2, 2] or metadata['inputs'][uv_index]['type'] != 3:
            raise ValueError('Actual UV shape/type differs')
        for i, row in enumerate(job['rows']):
            payload = sys.stdin.buffer.read(size * size * 3 // 2)
            if hashlib.sha256(payload).hexdigest() != row['nv12_sha256']:
                raise ValueError('Saved NV12 identity changed')
            raw = np.frombuffer(payload, dtype=np.uint8)
            inputs = [None, None]
            inputs[y_index] = raw[:size * size].reshape(1, size, size, 1)
            inputs[uv_index] = raw[size * size:].reshape(1, size // 2, size // 2, 2)
            if i == 0:
                for _ in range(5):
                    engine.infer(inputs)
            values, timing = engine.infer(inputs)
            logits = values[0].reshape(6)
            if not np.isfinite(logits).all():
                raise ValueError('Nonfinite real six-way BPU logits')
            probability = np.exp(logits - logits.max())
            probability /= probability.sum()
            outputs.append(dict(logits=logits.tolist(), probabilities=probability.tolist()))
            timings.append(timing)
        if sys.stdin.buffer.read(1):
            raise ValueError('Trailing stream bytes')
    report = dict(model_sha256=deployment['model_sha256'], actual_metadata=metadata, outputs=outputs, timings=timings,
        scope='Actual saved-NV12 J6M TensorEngine calls. CPU unpacks/softmaxes logits, learned CNN/ROI/residual placement requires HBM report. No camera, ROS, TF or vehicle control.')
    if job.get('result_encoding') == 'gzip':
        with gzip.open(args.root/'bpu_results.json.gz','wt',encoding='utf-8') as stream:
            json.dump(report,stream,separators=(',',':'))
    else:
        (args.root / 'bpu_results.json').write_text(json.dumps(report, indent=2))
    print('Evaluated %d six-way BPU ROIs' % len(outputs), flush=True)


if __name__ == '__main__':
    main()
