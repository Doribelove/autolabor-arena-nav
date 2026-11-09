#!/usr/bin/env python3
"""Run actual sequential HMCT bias correction with both executors."""
import argparse
import copy
import hashlib
import importlib
import json
import os
from pathlib import Path
import time

import numpy as np

from hmct.common import Dataset, add_model_outputs
from hmct.ir import load_model
from bias_prefix_executor import BiasPrefixExecutor, dependency_prefix


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--model', type=Path, required=True)
    parser.add_argument('--calibration-dir', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--isolated', action='store_true')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    replacement_executor = BiasPrefixExecutor
    executor_file = Path(__file__).with_name('bias_prefix_executor.py')
    if args.isolated:
        from bias_isolated_executor import IsolatedBiasExecutor
        replacement_executor = IsolatedBiasExecutor
        executor_file = Path(__file__).with_name('bias_isolated_executor.py')
        os.environ['FCOS_BIAS_ISOLATED_WORKDIR'] = str(args.output.resolve()/'isolated')
    module = importlib.import_module('hmct.quantizer.calibrater.weight.bias_correction')
    original_executor = module.ORTExecutor
    model = add_model_outputs(load_model(str(args.model)), output_op_types=['Conv', 'ConvTranspose'])
    convolutions = [node for node in model.graph.nodes if node.op_type in {'Conv', 'ConvTranspose'}]
    model = load_model(dependency_prefix(model.proto, convolutions[2].output_names[0]))
    correction = module.BiasCorrection({'bias_correction': {'num_sample': 2, 'metric': 'mse'}})
    model = correction.add_bias_input(model)
    files = [args.calibration_dir / ('%03d.npy' % i) for i in range(2)]
    dataset = Dataset({model.graph.input_names[0]: [np.load(path) for path in files]})
    before = {name: value.value.copy() for name, value in model.graph.variable_mappings.items() if value.is_param}
    timings = {}
    results = {}
    try:
        for mode, executor in [('baseline', original_executor), ('prefix', replacement_executor)]:
            module.ORTExecutor = executor
            started = time.monotonic()
            results[mode] = correction.calculate_correction(copy.deepcopy(model), dataset)
            timings[mode] = time.monotonic() - started
    finally:
        module.ORTExecutor = original_executor
    initializers = {}
    for mode, result in results.items():
        initializers[mode] = {name: value.value for name, value in result.graph.variable_mappings.items() if value.is_param}
    if set(initializers['baseline']) != set(initializers['prefix']):
        raise ValueError('Bias correction parameter identities differ')
    equal = all(np.array_equal(initializers['baseline'][name], initializers['prefix'][name]) for name in initializers['baseline'])
    changed = [name for name in before if not np.array_equal(before[name], initializers['baseline'][name])]
    report = dict(passed=equal and bool(changed), corrected_parameters_exactly_equal=equal,
        changed_parameters=changed, timings_s=timings,
        convolution_count=len([node for node in model.graph.nodes if node.op_type in {'Conv', 'ConvTranspose'}]),
        calibration=[dict(path=str(path.resolve()), sha256=sha(path)) for path in files],
        model_sha256=sha(args.model), sdk_bias_source_sha256=sha(module.__file__),
        source_sha256=sha(__file__), executor_sha256=sha(executor_file), isolated=args.isolated,
        scope='Two real calibration inputs and first three Conv prefix, running the unchanged HMCT sequential calculate_correction twice. This checks bias updates and executor interface; it is not the full 274-node/eight-input production result.')
    (args.output / 'comparison.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report), flush=True)
    if not report['passed']:
        raise ValueError('Actual bias correction did not match exactly or was trivial')


if __name__ == '__main__':
    main()
