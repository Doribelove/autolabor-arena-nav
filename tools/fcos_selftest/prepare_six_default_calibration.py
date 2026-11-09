#!/usr/bin/env python3
"""Compare official default calibration against the measured max baseline."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil

ROOT=Path(__file__).resolve().parents[2]
WORK=ROOT/'runtime/fcos_goal_20261108'


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False);source=WORK/'ptq_six_residual'
    original=json.loads((source/'job.json').read_bytes());config=json.loads((source/'compile.yaml').read_bytes())
    if len(original['calibration'])!=64 or sha(config['model_parameters']['onnx_model'])!=original['onnx_sha256']:
        raise ValueError('Same actual verified floating six-way model and original64training crops required')
    for row in original['calibration']:
        if sha(row['calibration_file'])!=row['tensor_sha256']:raise ValueError('Original training calibration changed')
    sdk=Path('/home/slam/j6m-dev-b/runtime/yolo11_compile_20261019_j4liv6zx/sdk-python/hmct/common/quant/load_quant_config.py')
    text=sdk.read_text()
    if 'activation_config["calibration_type"] = ["max", "kl"]'not in text:
        raise ValueError('Installed official default calibration source differs')
    config['model_parameters']['working_dir']=str(out/'build');config['calibration_parameters']['calibration_type']='default'
    config['compiler_parameters']['optimize_level']='O0'
    if config['model_parameters'].get('node_info'):raise ValueError('This comparison must not add precision overrides')
    (out/'compile.yaml').write_text(json.dumps(config,indent=2));shutil.copyfile(source/'job.json',out/'job.json')
    shutil.copytree(source/'export',out/'export',copy_function=os.link)
    recipe=dict(source_job_sha256=sha(source/'job.json'),original_float_onnx_sha256=original['onnx_sha256'],
        original64train_tensors_unchanged=True,weight_values_unchanged=True,precision_overrides=False,
        calibration_type='default',official_configuration_source=str(sdk),official_configuration_source_sha256=sha(sdk),
        official_expansion='max/KL,percentile0.99995/1.0,per_channel/asymmetric True/False,modelwise similarity .995; selection uses only calibration inputs, not task GT or validation scores.',
        scope='One official calibration recipe comparison, same64train data and float weights. O0 actual BPU precision/latency not yet measured; no production selection.')
    (out/'calibration_recipe.json').write_text(json.dumps(recipe,indent=2));(out/'source.py').write_bytes(Path(__file__).read_bytes());print(json.dumps(recipe),flush=True)


if __name__=='__main__':main()
