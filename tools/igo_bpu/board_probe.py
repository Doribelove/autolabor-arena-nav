#!/usr/bin/env python3
"""Run the small cost operator probe, never ROS or vehicle control.

This graph does not implement the IGO rollout/optimization/collision checks.
Timing it establishes the device/transfer floor, not an IGO speedup.
"""
import argparse
import hashlib
import json
from pathlib import Path
import time

import numpy as np
from native_tensor import TensorEngine


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, required=True)
    args = parser.parse_args()
    root = args.root
    model = root/'model.hbm'
    sha = hashlib.sha256(model.read_bytes()).hexdigest()
    rng = np.random.default_rng(20261107)
    weights = np.array([5., 1., 5., .04, .02], dtype=np.float32)
    tests = [np.zeros((1, 48, 21, 5), np.float32),
             np.ones((1, 48, 21, 5), np.float32)]
    tests.extend((rng.normal(size=(1, 48, 21, 5))*s).astype(np.float32)
                 for s in (.001, .1, 1., 10., 100.))
    accuracy, latency = [], []
    with TensorEngine(root/'tensor_executor.so', model, 'igo_cost_probe', sha) as engine:
        for x in tests:
            y, _ = engine.infer([x])
            expected = np.sum(x*x*weights, axis=(2, 3))
            error = np.abs(y[0]-expected)
            accuracy.append({'max_abs': float(error.max()),
                             'max_relative': float((error/np.maximum(np.abs(expected), 1e-12)).max())})
            np.testing.assert_allclose(y[0], expected, rtol=5e-5, atol=1e-5)
        x = tests[4]
        x.tofile(root/'input.bin')
        for i in range(110):
            start = time.perf_counter()
            _, parts = engine.infer([x])
            elapsed = 1000*(time.perf_counter()-start)
            start = time.perf_counter()
            np.sum(x*x*weights, axis=(2, 3))
            cpu = 1000*(time.perf_counter()-start)
            if i >= 10:
                latency.append(dict(parts, wall_ms=elapsed, numpy_reference_ms=cpu))
        report = {'scope': 'weighted square reduction probe only; NOT full IGO',
                  'model_sha256': sha, 'metadata': engine.metadata, 'load_ms': engine.load_ms,
                  'accuracy': accuracy, 'samples': latency,
                  'timing_ms': {k: {'p50': float(np.percentile([v[k] for v in latency], 50)),
                                     'p95': float(np.percentile([v[k] for v in latency], 95)),
                                     'max': max(v[k] for v in latency)} for k in latency[0]},
                  'production_igo_changed': False,
                  'note': 'numpy reference timing is not the C++ IGO baseline; device placement requires profiler evidence'}
    (root/'result.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps({'accuracy': accuracy, 'timing_ms': report['timing_ms']}))


if __name__ == '__main__':
    main()
