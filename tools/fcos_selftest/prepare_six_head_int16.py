#!/usr/bin/env python3
"""Keep the measured six-way model/calibration fixed, vary only its tiny head precision."""
import argparse
import copy
import hashlib
import json
import os
from pathlib import Path


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--source-job', type=Path, required=True)
    parser.add_argument('--board-report', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    source = args.source_job.resolve()
    report = json.loads(args.board_report.read_bytes())
    info = json.loads((source / 'model_info.json').read_bytes())
    if report['model_sha256'] != info['sha256'] or report['compiled_device_counts'] != {'Bpu': 1}:
        raise ValueError('Expected actual completed all-BPU six-way baseline')
    if report['ap50_drop']['paper'] <= .02:
        raise ValueError('This diagnostic is motivated by the actual paper quantization loss')
    path = source / 'build/fcos_six_residual_quant_info.json'
    quant = json.loads(path.read_bytes())
    selected = {name: row for name, row in quant.items()
        if name.startswith('/classifier/') or name == '/pool/GlobalAveragePool'}
    if sorted(row['type'] for row in selected.values()) != ['Add', 'Conv', 'Conv', 'Conv', 'GlobalAveragePool', 'Relu']:
        raise ValueError('Review changed actual ROI classifier topology')
    args.output.mkdir(parents=True, exist_ok=False)
    export = args.output / 'export'
    export.mkdir()
    for old in (source / 'export').iterdir():
        if old.is_file():
            os.link(old, export / old.name)
    # job.json describes the immutable float/calibration source. Preserve its
    # identity so exactly the same prepared NV12/float reference may be reused;
    # record changed compiler precision separately and hash it in the runner.
    (args.output / 'job.json').write_bytes((source / 'job.json').read_bytes())
    config = copy.deepcopy(json.loads((source / 'compile.yaml').read_bytes()))
    config['model_parameters']['working_dir'] = str((args.output / 'build').resolve())
    config['model_parameters']['node_info'] = {}
    for name, row in selected.items():
        hint = dict(InputType0='int16', OutputType='int16')
        if row['type'] in ['Conv', 'Add']:
            hint['InputType1'] = 'int16'
        config['model_parameters']['node_info'][name] = hint
    (args.output / 'compile.yaml').write_text(json.dumps(config, indent=2))
    proof = dict(source_job=str(source), source_config_sha256=sha(source / 'compile.yaml'),
        source_quant_info_sha256=sha(path), actual_board_report_sha256=sha(args.board_report),
        baseline_hbm_sha256=report['model_sha256'], selected=selected,
        requested_precision=config['model_parameters']['node_info'],
        onnx_sha256=sha(config['model_parameters']['onnx_model']),
        actual_pool_calibrated_cosine=float(quant['/pool/GlobalAveragePool']['cosine_similarity']),
        actual_head_add_calibrated_cosine=float(quant['/classifier/Add']['cosine_similarity']),
        interpretation='Calibrated cosine falls from GAP .985359 to head Add .942063; this suggests checking head quantization sensitivity, not proof that backbone error is absent. Same float weights,64 train ROIs,max-per-channel calibration and O1. Six head/pool ops request16bit; inspect actual advice/BPU/board error before accepting.')
    (args.output / 'precision_recipe.json').write_text(json.dumps(proof, indent=2))
    (args.output / 'source.py').write_bytes(Path(__file__).read_bytes())
    print(json.dumps(dict(output=str(args.output), requested_nodes=list(selected))), flush=True)


if __name__ == '__main__':
    main()
