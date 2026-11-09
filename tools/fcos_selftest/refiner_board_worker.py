#!/usr/bin/env python3
"""Private streamed-NV12 ROI inference through the generic J6M executor."""
import argparse
import hashlib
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
    deployment = job['deployment']
    size = job['input_size']
    results, timings = [], []
    with TensorEngine(deployment['library'], deployment['model'], deployment['model_name'], deployment['model_sha256']) as engine:
        metadata = engine.metadata
        if len(metadata['inputs']) != 2 or len(metadata['outputs']) != 1:
            raise ValueError('Expected actual two-plane NV12/one-logit output')
        ys = [i for i, spec in enumerate(metadata['inputs']) if spec['shape'] == [1, size, size, 1] and spec['type'] == 3]
        if len(ys) != 1:
            raise ValueError('Cannot identify actual byte Y input')
        y_index, uv_index = ys[0], 1 - ys[0]
        if metadata['inputs'][uv_index]['shape'] != [1, size // 2, size // 2, 2] or metadata['inputs'][uv_index]['type'] != 3:
            raise ValueError('Unexpected actual UV input')
        if np.prod(metadata['outputs'][0]['shape']) != 3:
            raise ValueError('Expected three actual classifier logits')
        for index, row in enumerate(job['rows']):
            payload = sys.stdin.buffer.read(size * size * 3 // 2)
            if hashlib.sha256(payload).hexdigest() != row['nv12_sha256']:
                raise ValueError('Streamed validation ROI identity changed')
            raw = np.frombuffer(payload, dtype=np.uint8)
            inputs = [None, None]
            inputs[y_index] = raw[:size * size].reshape(1, size, size, 1)
            inputs[uv_index] = raw[size * size:].reshape(1, size // 2, size // 2, 2)
            if index == 0:
                for _ in range(5):
                    engine.infer(inputs)
            values, timing = engine.infer(inputs)
            logits = values[0].reshape(3)
            if not np.isfinite(logits).all():
                raise ValueError('Non-finite actual board logits')
            probability = np.exp(logits - logits.max())
            probability /= probability.sum()
            results.append(dict(logits=logits.tolist(), probabilities=probability.tolist()))
            timings.append(timing)
        if sys.stdin.buffer.read(1):
            raise ValueError('Trailing input bytes')
    report = dict(model_sha256=deployment['model_sha256'], actual_metadata=metadata,
        outputs=results, timings=timings, input_transport='stdin_stream',
        scope='Saved224x224 NV12 ROI model calls. CPU unpacks/dequantizes logits and softmax; learned feature extraction and classifier placement must be established by actual HBM metadata. No camera, ROS, TF or vehicle control.')
    (args.root / 'bpu_results.json').write_text(json.dumps(report, indent=2))
    print('Evaluated ' + str(len(results)) + ' actual BPU ROIs', flush=True)


if __name__ == '__main__':
    main()
