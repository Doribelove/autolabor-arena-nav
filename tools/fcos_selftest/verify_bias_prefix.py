#!/usr/bin/env python3
"""Compare actual quantized Conv tensors with dependency-only execution."""
import argparse
import hashlib
import json
from pathlib import Path
import time

import numpy as np

from hmct.common import add_model_outputs
from hmct.executor import ORTExecutor
from hmct.ir import load_model

from bias_prefix_executor import dependency_prefix


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--model', type=Path, required=True)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--indices', default='0,90,182,273')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    started = time.monotonic()
    model = add_model_outputs(load_model(str(args.model)), output_op_types=['Conv', 'ConvTranspose'])
    nodes = [node for node in model.graph.nodes if node.op_type in {'Conv', 'ConvTranspose'}]
    indices = [int(value) for value in args.indices.split(',')]
    if any(index < 0 or index >= len(nodes) for index in indices):
        raise ValueError('Conv index outside graph')
    build_started = time.monotonic()
    executor = ORTExecutor(model).create_session()
    build_seconds = time.monotonic() - build_started
    inputs = executor._prepare_input(np.load(args.input), check_type=True)
    report = dict(model=str(args.model.resolve()), model_sha256=sha(args.model),
        input=str(args.input.resolve()), input_sha256=sha(args.input), conv_count=len(nodes),
        original_node_count=len(model.graph.nodes), formal_output_count=len(executor.get_outputs()),
        full_session_build_s=build_seconds, sdk_source_unchanged=True,
        pruning='Exact reverse dependencies; original node order/attributes and exposed ancestor Conv outputs retained',
        source_sha256=sha(__file__), executor_sha256=sha(Path(__file__).with_name('bias_prefix_executor.py')),
        passed=False, results=[])
    for index in indices:
        name = nodes[index].output_names[0]
        begin = time.monotonic()
        expected = executor._sess.run([name], inputs)[0]
        full_seconds = time.monotonic() - begin
        begin = time.monotonic()
        prefix = dependency_prefix(executor._model, name)
        prefix_executor = ORTExecutor(prefix).create_session()
        prefix_build_seconds = time.monotonic() - begin
        begin = time.monotonic()
        actual = prefix_executor._sess.run([name], inputs)[0]
        prefix_seconds = time.monotonic() - begin
        finite = bool(np.isfinite(expected).all() and np.isfinite(actual).all())
        equal = finite and bool(np.array_equal(expected, actual))
        row = dict(index=index, output_name=name, shape=list(expected.shape), finite=finite,
            exactly_equal=equal, max_abs_error=float(np.max(np.abs(expected-actual))),
            baseline_s=full_seconds, prefix_build_s=prefix_build_seconds, prefix_s=prefix_seconds,
            inference_speedup=full_seconds/prefix_seconds,
            prefix_node_count=len(prefix.graph.node), prefix_output_count=len(prefix.graph.output),
            tensor_sha256=hashlib.sha256(expected.tobytes()).hexdigest())
        report['results'].append(row)
        report['elapsed_s'] = time.monotonic()-started
        (args.output/'comparison.json').write_text(json.dumps(report, indent=2))
        print(json.dumps(row), flush=True)
        del prefix_executor, prefix, actual, expected
        if not equal:
            raise ValueError('Bias prefix is not exactly equivalent at '+name)
    report['passed'] = all(row['exactly_equal'] for row in report['results'])
    report['elapsed_s'] = time.monotonic()-started
    (args.output/'comparison.json').write_text(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
