#!/usr/bin/env python3
"""Prepare a bias-correction-only HMCT comparison on the fixed 32 inputs."""
import argparse
import hashlib
import json
from pathlib import Path


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--source-job', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--samples', type=int, default=8)
    args = parser.parse_args()
    source = args.source_job.resolve()
    config = json.loads((source / 'compile.yaml').read_text())
    job = json.loads((source / 'job.json').read_text())
    process = json.loads((source / 'process.json').read_text())
    if process['returncode'] != 0 or job['export']['input_contract'] != 'normalized_yuv444':
        raise ValueError('Expected the completed, verified normalized baseline')
    parameters = config['calibration_parameters']
    if parameters.get('calibration_type') != 'max' or parameters.get('per_channel') is not True or set(parameters) != {'cal_data_dir', 'calibration_type', 'per_channel'}:
        raise ValueError('Expected the unchanged max/per-channel baseline recipe')
    rows = job['calibration']
    if len(rows) != 32 or not 1 <= args.samples <= len(rows):
        raise ValueError('Expected the original 32 inputs and a valid bias sample count')
    files = {Path(row['file']).resolve() for row in rows}
    if files != set(Path(parameters['cal_data_dir']).glob('*.npy')):
        raise ValueError('Calibration files differ from the baseline')
    for row in rows:
        if sha(row['file']) != row['sha256'] or sha(row['path']) != row['source_sha256']:
            raise ValueError('Calibration input changed')
    graph = Path(config['model_parameters']['onnx_model'])
    if sha(graph) != job['export']['onnx_sha256']:
        raise ValueError('Float graph identity changed')
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    config['model_parameters']['working_dir'] = str(out / 'build')
    config['compiler_parameters']['input_source'] = {'images_normalized_yuv444': 'pyramid'}
    # Matching tc_ui passes these documented legacy extra calibration keys to
    # HMCT's load_quant_config_by_legacy -> model_config.weight.bias_correction.
    # Activation calibration, data order, precision and O0 remain unchanged.
    parameters.update(bias_sample=args.samples, bias_metric='mse')
    (out / 'compile.yaml').write_text(json.dumps(config, indent=2))
    sdk = Path(__file__).resolve().parents[2] / 'runtime/fcos_goal_20261108/oe391_ptq/site'
    sdk_files = ['hmct/common/quant/load_quant_config.py',
        'hmct/quantizer/calibrater/create_pipeline.py',
        'hmct/quantizer/calibrater/weight/bias_correction.py',
        'horizon_tc_ui/compile/ptq_model_builder.py']
    report = dict(source_job=str(source), source_config_sha256=sha(source / 'compile.yaml'),
        source_job_sha256=sha(source / 'job.json'), onnx_sha256=sha(graph), calibration=rows,
        bias_samples=args.samples, bias_metric='mse',
        expected_bias_inputs=[{key: row.get(key) for key in ['file', 'sha256', 'source', 'camera']} for row in rows[:args.samples]],
        sdk_source_sha256={name: sha(sdk / name) for name in sdk_files}, script_sha256=sha(__file__),
        scope='Same 32 normalized calibration tensors/order, original float checkpoint and max/per-channel/O0. HMCT may adjust quantized Conv biases using the first N calibration samples. This is PTQ correction, not QAT; no new labels, test images or production change. SDK similarity selection does not prove detection accuracy; actual board validation still required.')
    (out / 'precision_recipe.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(dict(output=str(out), calibration_images=len(rows), bias_samples=args.samples, metric='mse')))


if __name__ == '__main__':
    main()
