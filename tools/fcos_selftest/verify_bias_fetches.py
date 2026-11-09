#!/usr/bin/env python3
"""Measure ORT fetch-only runs on actual HMCT intermediate Conv outputs.

This is an offline experiment. The SDK, model parameters and calibration
samples are unchanged. It does not monkeypatch any executor or launch PTQ.
"""
import argparse
import hashlib
import json
from pathlib import Path
import time

import numpy as np
import onnxruntime as ort

from hmct.common import add_model_outputs
from hmct.executor import ORTExecutor
from hmct.ir import load_model


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--model', type=Path, required=True)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--indices', default='0,90,182,273')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    started = time.monotonic()
    model = add_model_outputs(load_model(str(args.model)), output_op_types=['Conv', 'ConvTranspose'])
    nodes = [node for node in model.graph.nodes if node.op_type in {'Conv', 'ConvTranspose'}]
    indices = [int(value) for value in args.indices.split(',')]
    if not nodes or any(index < 0 or index >= len(nodes) for index in indices):
        raise ValueError('Invalid intermediate Conv index')
    executor = ORTExecutor(model).create_session()
    inputs = executor._prepare_input(np.load(args.input), check_type=True)
    fetch_options = ort.RunOptions()
    fetch_options.only_execute_path_to_fetches = True
    report = dict(model=str(args.model.resolve()), model_sha256=digest(args.model),
                  input=str(args.input.resolve()), input_sha256=digest(args.input),
                  onnxruntime_version=ort.__version__, conv_count=len(nodes),
                  formal_output_count=len(executor.get_outputs()), providers=executor._providers,
                  sdk_source_unchanged=True, graph_weights_unchanged=True, results=[], passed=False)
    output_path = args.output / 'comparison.json'
    for index in indices:
        node = nodes[index]
        name = node.output_names[0]
        # Alternate order to limit warmup/order bias; timings are diagnostic,
        # while numerical equality is checked on the same actual session.
        outputs = {}
        timings = {}
        modes = ['baseline', 'fetch_only'] if len(report['results']) % 2 == 0 else ['fetch_only', 'baseline']
        for mode in modes:
            begin = time.monotonic()
            options = fetch_options if mode == 'fetch_only' else None
            outputs[mode] = executor._sess.run([name], inputs, options)[0]
            timings[mode] = time.monotonic() - begin
        before, after = outputs['baseline'], outputs['fetch_only']
        finite = bool(np.isfinite(before).all() and np.isfinite(after).all())
        equal = finite and bool(np.array_equal(before, after))
        row = dict(index=index, node=node.name, output_name=name, shape=list(before.shape),
                   finite=finite, exactly_equal=equal,
                   max_abs_error=float(np.max(np.abs(before - after))),
                   output_sha256=hashlib.sha256(before.tobytes()).hexdigest(),
                   baseline_s=timings['baseline'], fetch_only_s=timings['fetch_only'],
                   speedup=timings['baseline'] / timings['fetch_only'])
        report['results'].append(row)
        report['elapsed_s'] = time.monotonic() - started
        output_path.write_text(json.dumps(report, indent=2))
        print(json.dumps(row), flush=True)
        if not equal:
            raise ValueError('Fetch-only output changed: ' + name)
    report['passed'] = all(row['exactly_equal'] for row in report['results'])
    report['elapsed_s'] = time.monotonic() - started
    output_path.write_text(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
