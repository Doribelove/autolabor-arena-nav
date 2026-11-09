#!/usr/bin/env python3
"""Run verified-graph PTQ with a process-local bias-prefix executor.

HMCT's bias formula, node traversal, correction acceptance and final model
selection are untouched. No SDK file is edited; all other PTQ executors use
the original implementation. This optional experiment still needs HBM and
same-input detection validation.
"""
import argparse
import hashlib
import importlib
import json
from pathlib import Path
import shutil
import sys


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--verification', type=Path, required=True)
    parser.add_argument('--prefix-proof', type=Path, required=True)
    parser.add_argument('--correction-proof', type=Path, required=True)
    args = parser.parse_args()
    from bias_prefix_executor import BiasPrefixExecutor
    executor_file = Path(__file__).with_name('bias_prefix_executor.py')
    prefix = json.loads(args.prefix_proof.read_text())
    correction = json.loads(args.correction_proof.read_text())
    if any(not proof.get('passed') or proof.get('executor_sha256') != sha(executor_file)
           for proof in [prefix, correction]):
        raise ValueError('Actual tensor and sequential-correction proofs required for this executor')
    bias_module = importlib.import_module('hmct.quantizer.calibrater.weight.bias_correction')
    if correction['sdk_bias_source_sha256'] != sha(bias_module.__file__):
        raise ValueError('HMCT bias implementation changed since verification')
    config = json.loads(args.config.read_text())
    if config['calibration_parameters'].get('bias_sample') != 8:
        raise ValueError('This controlled experiment expects the eight-sample recipe')
    output = args.config.resolve().parent
    snapshots = output / 'source'
    snapshots.mkdir(exist_ok=False)
    files = [Path(__file__), executor_file, Path(__file__).with_name('compile_optimized.py')]
    for path in files:
        shutil.copy2(path, snapshots / path.name)
    record = dict(override_module=bias_module.__name__, original_executor=str(bias_module.ORTExecutor),
        experiment_executor='bias_prefix_executor.BiasPrefixExecutor',
        prefix_proof=str(args.prefix_proof.resolve()), prefix_proof_sha256=sha(args.prefix_proof),
        correction_proof=str(args.correction_proof.resolve()), correction_proof_sha256=sha(args.correction_proof),
        source_sha256={path.name: sha(path) for path in files},
        sdk_bias_source_sha256=sha(bias_module.__file__), sdk_files_unchanged=True,
        scope='Actual intermediate equality was verified for four representative Conv outputs on one calibration input; sequential updates verified on the first three Conv and two inputs. Not an exhaustive 274-node/eight-input equality claim. All final accuracy/performance still require independent board comparison.')
    (output / 'executor_override.json').write_text(json.dumps(record, indent=2))
    print(json.dumps(record), flush=True)
    original = bias_module.ORTExecutor
    try:
        bias_module.ORTExecutor = BiasPrefixExecutor
        from compile_optimized import main as compile_main
        sys.argv = [str(Path(__file__).with_name('compile_optimized.py')),
                    '--config', str(args.config), '--verification', str(args.verification)]
        compile_main()
    finally:
        bias_module.ORTExecutor = original


if __name__ == '__main__':
    main()
