#!/usr/bin/env python3
"""Private PTQ bias experiment with a fresh ORT process per layer."""
import argparse
import hashlib
import importlib
import json
import os
from pathlib import Path
import shutil
import sys


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--config',type=Path,required=True)
    parser.add_argument('--verification',type=Path,required=True)
    parser.add_argument('--prefix-proof',type=Path,required=True)
    parser.add_argument('--correction-proof',type=Path,required=True)
    args = parser.parse_args()
    from bias_isolated_executor import IsolatedBiasExecutor
    here = Path(__file__).parent
    prefix = json.loads(args.prefix_proof.read_text())
    correction = json.loads(args.correction_proof.read_text())
    if not prefix.get('passed') or prefix['executor_sha256'] != sha(here/'bias_prefix_executor.py'):
        raise ValueError('Dependency-prefix tensor proof mismatch')
    if (not correction.get('passed') or not correction.get('isolated')
            or correction['executor_sha256'] != sha(here/'bias_isolated_executor.py')):
        raise ValueError('Actual isolated sequential bias update proof required')
    module = importlib.import_module('hmct.quantizer.calibrater.weight.bias_correction')
    if correction['sdk_bias_source_sha256'] != sha(module.__file__):
        raise ValueError('SDK bias implementation changed')
    config = json.loads(args.config.read_text())
    if config['calibration_parameters'].get('bias_sample') != 8:
        raise ValueError('Expected the controlled bias8 recipe')
    output = args.config.resolve().parent
    os.environ['FCOS_BIAS_ISOLATED_WORKDIR'] = str(output/'isolated')
    snapshots = output/'source'
    snapshots.mkdir(exist_ok=False)
    files = [Path(__file__),here/'bias_isolated_executor.py',here/'bias_prefix_executor.py',here/'compile_optimized.py']
    for path in files:
        shutil.copy2(path,snapshots/path.name)
    record = dict(executor='IsolatedBiasExecutor',
        source_sha256={path.name:sha(path)for path in files},
        sdk_bias_source_sha256=sha(module.__file__),sdk_files_unchanged=True,
        prefix_proof=str(args.prefix_proof.resolve()),prefix_proof_sha256=sha(args.prefix_proof),
        correction_proof=str(args.correction_proof.resolve()),correction_proof_sha256=sha(args.correction_proof),
        reason='Previous in-process prefix job aborted134 with glibc heap-corruption message after20 nodes. Root cause not established; fresh per-layer child heaps are a stability experiment.',
        scope='Same HMCT bias math/8 inputs; dependency prefixes and per-layer process lifetimes change. First3 Conv/2-input correction proof, not full274-node stability or BPU accuracy acceptance.')
    (output/'executor_override.json').write_text(json.dumps(record,indent=2))
    original = module.ORTExecutor
    try:
        module.ORTExecutor = IsolatedBiasExecutor
        from compile_optimized import main as compile_main
        sys.argv = [str(here/'compile_optimized.py'),'--config',str(args.config),'--verification',str(args.verification)]
        compile_main()
    finally:
        module.ORTExecutor = original


if __name__ == '__main__':
    main()
