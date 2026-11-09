#!/usr/bin/env python3
"""Use measured GAP error to request precision in the final backbone stages."""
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
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    source=WORK/'ptq_six_residual';head=WORK/'ptq_six_head16'
    diagnosis=json.loads((WORK/'six_feature_tap_measure/comparison.json').read_bytes())
    if diagnosis['status']!='actual_feature_tap_control_passed'or diagnosis['control']['maximum_abs_logit_difference']!=0:
        raise ValueError('Actual original-logit-preserving feature decomposition required')
    if diagnosis['backbone_induced_logit_error']['rmse']<=diagnosis['head_quantization_logit_error']['rmse']*5:
        raise ValueError('This backbone precision experiment needs measured backbone-dominated error')
    config=json.loads((head/'compile.yaml').read_bytes())
    quant=json.loads((source/'build/fcos_six_residual_quant_info.json').read_bytes())
    selected={}
    for name,info in quant.items():
        if not any(name.startswith('/backbone/_blocks_conv.%d/'%index)for index in [23,24,25]):continue
        if info['type']not in['Conv','Relu','Add']:continue
        hint=dict(InputType0='int16',OutputType='int16')
        if info['type']in['Conv','Add']:hint['InputType1']='int16'
        config['model_parameters']['node_info'][name]=hint;selected[name]=info
    for index in [23,24,25]:
        block=[name for name in selected if name.startswith('/backbone/_blocks_conv.%d/'%index)]
        for group in ['_expand_conv','_depthwise_conv','_project_conv']:
            if len([name for name in block if '/'+group+'/'in name and selected[name]['type']=='Conv'])!=1:
                raise ValueError('Missing actual convolution in requested backbone block: '+str(index)+'/'+group)
    config['model_parameters']['working_dir']=str(out/'build');config['compiler_parameters']['optimize_level']='O0'
    (out/'compile.yaml').write_text(json.dumps(config,indent=2));shutil.copyfile(source/'job.json',out/'job.json')
    shutil.copytree(source/'export',out/'export',copy_function=os.link)
    recipe=dict(source_job=str(source),source_job_sha256=sha(source/'job.json'),
        original_float_onnx_sha256=sha(config['model_parameters']['onnx_model']),
        train_only_feature_decomposition_sha256=sha(WORK/'six_feature_tap_measure/comparison.json'),
        requested_precision=config['model_parameters']['node_info'],backbone_selected=selected,
        original64train_calibration_unchanged=True,optimize_level='O0',
        interpretation='Actual64train decomposition: backbone-induced logit RMSE .786789 versus head quantization .052085. Request16bit in backbone blocks23-25 plus existing pool/head hints. Actual bit widths, placement, speed and11111ROI precision still require compilation and board validation.')
    (out/'precision_recipe.json').write_text(json.dumps(recipe,indent=2));(out/'source.py').write_bytes(Path(__file__).read_bytes())
    print(json.dumps(dict(status='prepared',backbone_operators=len(selected),total_requested_operators=len(recipe['requested_precision']),float_weights_unchanged=True)),flush=True)


if __name__=='__main__':main()
