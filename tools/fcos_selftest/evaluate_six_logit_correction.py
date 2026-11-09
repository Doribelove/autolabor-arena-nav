#!/usr/bin/env python3
"""Train-only six-logit correction diagnosis on already measured BPU outputs."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

import numpy as np

from fit_six_class_refiner import unique_objects
from train_native import ROOT, CLASSES


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def distribution(values):
    return dict(median=float(np.median(values)),p95=float(np.percentile(values,95)),maximum=float(max(values)))


def predictions(prepared, proposals, outputs, correction):
    result=copy.deepcopy(proposals)
    for image in result:
        for row in image:row['confidence']=0.
    errors,agreement=[],[]
    for row,observed in zip(prepared['rows'],outputs):
        if correction is None:
            probability=np.asarray(observed['probabilities'])
        else:
            slope,intercept=correction
            logits=np.asarray(observed['logits'],np.float32)*slope.astype(np.float32)+intercept.astype(np.float32)
            probability=np.exp(logits-logits.max());probability/=probability.sum()
        if probability.shape!=(6,)or not np.isfinite(probability).all():raise ValueError('Invalid actual corrected probability')
        category=int(probability.argmax());value=result[row['image_index']][row['proposal_index']]
        if value['bbox_original']!=row['bbox_original']:raise ValueError('Source proposal geometry differs')
        value.update(detector_class_id=row['original_class_id'],detector_confidence=row['original_confidence'],
            class_id=category,class_name=CLASSES[category],is_trash=category!=5,
            six_class_probabilities=probability.tolist(),confidence=float(row['original_confidence']*probability[category]))
        errors.append(float(np.max(np.abs(probability-row['float_probabilities']))))
        agreement.append(category==int(np.argmax(row['float_probabilities'])))
    return [unique_objects(image)for image in result],dict(probability_error=distribution(errors),argmax_agreement=float(np.mean(agreement)))


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--calibration',type=Path,required=True)
    parser.add_argument('--prepared',type=Path,required=True)
    parser.add_argument('--reference',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--calibration-unit',default='autolabor-fcos-six-output-bias.service')
    args=parser.parse_args()
    started=time.monotonic()
    while True:
        state=subprocess.check_output(['systemctl','--user','show',args.calibration_unit,'-p','MainPID','-p','ActiveState'],text=True)
        state=dict(row.split('=',1)for row in state.splitlines())
        if state['ActiveState']not in ['active','activating','deactivating']:break
        if state['MainPID']=='0'or not(Path('/proc')/state['MainPID']).exists():raise ValueError('Train calibration unit lacks actual live process')
        time.sleep(10)
    args.output.mkdir(parents=True,exist_ok=False)
    calibration=json.loads(args.calibration.read_bytes());parent=args.calibration.parent
    training=json.loads((parent/'job.json').read_bytes());measured=json.loads((parent/'measured.json').read_bytes())
    if (calibration['kind']!='six'or calibration['status']!='calibrated_train_only'or calibration['samples']!=64
            or sha(parent/'job.json')!=calibration['calibration_job_sha256']
            or sha(parent/'measured.json')!=calibration['actual_measurements_sha256']
            or any(row['split']!='train'for row in training['calibration'])):
        raise ValueError('Original actual64 train-only calibration proof required')
    x=np.asarray([row['means'][0]for row in measured['rows']],np.float64)
    y=np.asarray([row['float_means'][0]for row in training['calibration']],np.float64)
    if x.shape!=(64,6)or y.shape!=(64,6)or not np.isfinite(x).all()or not np.isfinite(y).all():
        raise ValueError('Actual six-logit training pairs incomplete')
    mean_x,mean_y=x.mean(0),y.mean(0);variance=((x-mean_x)**2).sum(0)
    if np.any(variance<=1e-8):raise ValueError('Insufficient train logit variation for diagonal affine fit')
    slope=((x-mean_x)*(y-mean_y)).sum(0)/variance;intercept=mean_y-slope*mean_x
    offset=np.asarray(calibration['offsets'],np.float64)
    if offset.shape!=(1,6):raise ValueError('Expected one fixed train-only six-logit offset')
    recipes=dict(original_control=None,mean_bias=(np.ones(6),-offset[0]),diagonal_affine=(slope,intercept))
    # Freeze both explicit train-derived recipes before loading any validation
    # predictions. This script does not search, fit or retune them on val.
    parameters={name:None if value is None else dict(slope=value[0].tolist(),intercept=value[1].tolist(),
        train_per_class_rmse=np.sqrt(np.mean((x*value[0]+value[1]-y)**2,axis=0)).tolist())for name,value in recipes.items()}
    parameter_record=dict(calibration_sha256=sha(args.calibration),recipes=parameters,
        uncorrected_train_per_class_rmse=np.sqrt(np.mean((x-y)**2,axis=0)).tolist(),
        source_sha256=sha(__file__),scope='Two fixed unlabeled64train paired-output corrections, mean shift and6 independent least-squares affine maps. No validation or test fit, no target category override.')
    (args.output/'frozen_train_parameters.json').write_text(json.dumps(parameter_record,indent=2))
    prepared=json.loads((args.prepared/'evaluation.json').read_bytes())
    observed=json.loads((args.reference/'bpu_results.json').read_bytes())
    reference=json.loads((args.reference/'comparison.json').read_bytes())
    if (observed['model_sha256']!=calibration['model_sha256']or observed['model_sha256']!=reference['model_sha256']
            or len(observed['outputs'])!=len(prepared['rows'])or prepared['images']!=166
            or sha(args.prepared/'source_proposals.json')!=prepared['source_proposals_sha256']
            or sha(args.prepared/'instances_val.json')!=prepared['annotations_sha256']):
        raise ValueError('Actual measured ROI model/input/geometry identity differs')
    proposals=json.loads((args.prepared/'source_proposals.json').read_bytes());results={}
    for name,correction in recipes.items():
        values,diagnosis=predictions(prepared,proposals,observed['outputs'],correction)
        if correction is None and values!=json.loads((args.reference/'predictions.json').read_bytes()):
            raise ValueError('Original full166 actual BPU control predictions changed')
        path=args.output/(name+'_predictions.json');path.write_text(json.dumps(values))
        with (args.output/(name+'_coco.log')).open('w')as log:
            subprocess.run([sys.executable,str(ROOT/'tools/fcos_selftest/audit_operating_points.py'),
                '--annotations',str(args.prepared/'instances_val.json'),'--predictions',str(path),
                '--output',str(args.output/(name+'_coco.json'))],check=True,stdout=log,stderr=subprocess.STDOUT)
        metrics=json.loads((args.output/(name+'_coco.json')).read_bytes())['per_class']
        ap50={n:v['coco_ap50']for n,v in metrics.items()};drops={n:reference['float_ap50'][n]-v for n,v in ap50.items()}
        if correction is None and ap50!=reference['bpu_ap50']:raise ValueError('Original standard COCO control differs')
        results[name]=dict(ap50=ap50,ap50_drop=drops,quantization_precision_within_target=all(v<=.02 for v in drops.values()),**diagnosis)
    report=dict(status='completed_saved_actual_bpu_diagnosis',images=166,rois=len(observed['outputs']),results=results,
        original_predictions_exact=True,model_sha256=calibration['model_sha256'],actual_bpu_results_sha256=sha(args.reference/'bpu_results.json'),
        frozen_train_parameters_sha256=sha(args.output/'frozen_train_parameters.json'),elapsed_s=time.monotonic()-started,
        scope='Original full11111 actual BPU ROI outputs and fixed float proposals. CPU diagnostic logit correction only; not a BPU-folded model, whole-pipeline quantization, final-test or vehicle acceptance.')
    (args.output/'comparison.json').write_text(json.dumps(report,indent=2));(args.output/'source.py').write_bytes(Path(__file__).read_bytes())
    print(json.dumps(dict(status=report['status'],results=results)),flush=True)


if __name__=='__main__':main()
