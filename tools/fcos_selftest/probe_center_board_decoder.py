#!/usr/bin/env python3
"""Verify the no-Torch center decoder on all166 actual cached validation outputs."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import time

import numpy as np
import torch

from train_native import ROOT, Samples, metrics
sys.path.insert(0,str(ROOT/'distribution/j6m_bpu_navigation/surround'))
from fcos_center_tensor import FcosCenterBinding, decode_center, merge_center_predictions
from native_center_aux import decode_auxiliary
from train_center_aux import merge_focus

WORK=ROOT/'runtime/fcos_goal_20261108'


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def numeric_control(first, second):
    if len(first)!=len(second):raise ValueError('Numeric decoder candidate count differs')
    score,box=0.,0.
    for a,b in zip(first,second):
        if a['class_id']!=b['class_id']:raise ValueError('Numeric decoder class/order differs')
        np.testing.assert_allclose(a['confidence'],b['confidence'],rtol=2e-6,atol=1e-7)
        np.testing.assert_allclose(a['bbox_original'],b['bbox_original'],rtol=2e-6,atol=3e-4)
        score=max(score,abs(a['confidence']-b['confidence']))
        box=max(box,max(abs(x-y)for x,y in zip(a['bbox_original'],b['bbox_original'])))
    return score,box


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False);torch.set_num_threads(2);started=time.monotonic()
    diagnosis=json.loads((WORK/'candidate_geometry_audit/diagnosis.json').read_bytes())
    export=json.loads((WORK/'ptq_trained_center1280/job.json').read_bytes())
    old=WORK/'train_center_aux_giou/epoch_05.pt';selected=WORK/'train_center_aux_giou/best.pt'
    if sha(old)!=diagnosis['auxiliary_checkpoint_sha256'] or sha(selected)!=export['proof']['auxiliary_checkpoint_sha256']:
        raise ValueError('Actual raw-cache/export checkpoint lineage differs')
    a=torch.load(str(old),map_location='cpu')['state_dict'];b=torch.load(str(selected),map_location='cpu')['state_dict']
    if a.keys()!=b.keys() or not all(torch.equal(a[k],b[k])for k in a):
        raise ValueError('Actual raw-cache/selected auxiliary weights differ')
    cache=WORK/'center_aux_feature_cache'
    contract=json.loads((cache/'contract.json').read_bytes());dataset=Samples(Path(contract['data']),'val')
    rows=[json.loads(line)for line in (cache/'index.jsonl').read_text().splitlines()]
    rows=[row for row in rows if row['split']=='val']
    if len(rows)!=166 or len(diagnosis['trace'])!=166 or diagnosis['annotations_sha256']!=sha(dataset.root/'instances_val.json'):
        raise ValueError('Expected fixed166 actual cached val outputs')
    numpy_predictions,reference_predictions,trace=[],[],[];maximum_score=maximum_box=0.
    for i,(row,record)in enumerate(zip(rows,diagnosis['trace'])):
        raw_path=WORK/'candidate_geometry_audit'/record['raw_file']
        if row['file_name']!=record['file_name'] or sha(raw_path)!=record['raw_sha256']:
            raise ValueError('Actual cached raw tensor identity changed')
        saved=np.load(raw_path);auxiliary=[saved['aux_%02d'%j]for j in range(3)]
        reference=decode_auxiliary(auxiliary,row['scale'],row['valid_size'],row['original_size'])
        actual=decode_center(auxiliary,row['scale'],row['valid_size'],row['original_size'])
        score,box=numeric_control(reference,actual);maximum_score=max(maximum_score,score);maximum_box=max(maximum_box,box)
        original=row['original_predictions']
        first=merge_focus(original,reference,row['scale'],False)
        second=merge_center_predictions(original,actual,row['scale'])
        numeric_control(first,second)
        reference_predictions.append(first);numpy_predictions.append(second)
        trace.append(dict(file_name=row['file_name'],raw_sha256=record['raw_sha256'],auxiliary_detections=len(actual),
            maximum_score_difference=score,maximum_box_difference_px=box))
    first,second=metrics(dataset,reference_predictions),metrics(dataset,numpy_predictions)
    if first!=second:raise ValueError('Full166 standard evaluation changed under numeric decoding')
    # Exercise metadata order and both documented tensor layouts on actual
    # cached outputs. This is a binding simulation, not evidence of an HBM.
    proof=export['proof'];values=[saved['fcos_%02d'%j][None]for j in range(15)]+auxiliary
    indices=list(range(17,-1,-1));permuted=[];specs=[]
    for j in indices:
        value=values[j]
        if j%2:value=value.transpose(0,2,3,1)
        permuted.append(value);specs.append(dict(name=proof['output_names'][j],shape=list(value.shape),type=7))
    binding=FcosCenterBinding(dict(inputs=[dict(name='y',shape=[1,1280,1280,1],type=3),dict(name='uv',shape=[1,640,640,2],type=3)],outputs=specs))
    main,aux=binding.normalize_outputs(permuted)
    for expected,observed in zip(values[:15],[v[None]for v in main]):np.testing.assert_array_equal(expected,observed)
    for expected,observed in zip(values[15:],aux):np.testing.assert_array_equal(expected,observed)
    result=dict(status='numeric_decoder_and_binding_controls_passed',images=166,actual_auxiliary_weights_equal=True,
        full166_metrics_exact=True,validation=second,maximum_score_difference=maximum_score,maximum_box_difference_px=maximum_box,
        simulated_permuted_metadata_and_layouts_exact=True,trace=trace,elapsed_s=time.monotonic()-started,
        export_job_sha256=sha(WORK/'ptq_trained_center1280/job.json'),raw_cache_diagnosis_sha256=sha(WORK/'candidate_geometry_audit/diagnosis.json'),
        source_sha256={str(p):sha(p)for p in [Path(__file__),Path(__file__).with_name('fcos_center_tensor.py')]},
        scope='All166 actual CUDA cached auxiliary outputs, original Torch decoder and no-Torch CPU decoder/merge; simulated binding permutation/layout control. No HBM metadata, BPU accuracy, final tests or vehicle acceptance claim.')
    (args.output/'run.json').write_text(json.dumps(result,indent=2));(args.output/'predictions.json').write_text(json.dumps(numpy_predictions))
    print(json.dumps({k:v for k,v in result.items()if k not in ['trace','validation','source_sha256']}),flush=True)


if __name__=='__main__':main()
