#!/usr/bin/env python3
"""Offline weight-mean / training-only BN-statistics controlled experiments.

No optimizer is created. Parameters and original checkpoints stay unchanged
in the BN branch. Variants are chosen on fixed validation, never final tests.
"""
import argparse
import collections
import copy
import hashlib
import io
import json
from pathlib import Path
import random
import shutil
import time

import cv2
import numpy as np
import torch
from torch.utils.data import DataLoader, Subset

from evaluate_focus import predict
from native_float import build_model, checkpoint_with_metadata
from train_native import Samples, collate, metrics, ROOT


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


@torch.no_grad()
def evaluate(model, data, directory):
    model.eval()
    predictions = []
    for row in data.rows:
        image = cv2.imread(str(data.root/row['file_name']))
        if image is None or image.shape[:2] != (row['height'],row['width']):
            raise ValueError('Validation image geometry differs')
        predictions.append(predict(model,image))
    result = metrics(data,predictions)
    (directory/'predictions.json').write_text(json.dumps(predictions))
    (directory/'validation.json').write_text(json.dumps(result,indent=2))
    return result


def score(result):
    return .5*result['mean_ap50']+.25*sum(result['per_class'][c]['ap50'] for c in ['cigarette','paper'])


@torch.no_grad()
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--checkpoint',type=Path,required=True)
    parser.add_argument('--neighbors',type=Path,nargs='+',required=True)
    parser.add_argument('--data',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--calibration-count',type=int,default=512)
    parser.add_argument('--batch-size',type=int,default=4)
    args = parser.parse_args()
    for path in [args.checkpoint,*args.neighbors]:
        if not path.is_file():
            raise ValueError('Expected an existing checkpoint: '+str(path))
    if args.calibration_count<=0 or args.batch_size<=0:
        raise ValueError('Expected positive calibration dimensions')
    out = args.output.resolve()
    out.mkdir(parents=True,exist_ok=False)
    (out/'source.py').write_bytes(Path(__file__).read_bytes())
    torch.set_num_threads(2)
    cv2.setNumThreads(1)
    torch.backends.cuda.matmul.allow_tf32=False
    torch.backends.cudnn.allow_tf32=False
    state,metadata = checkpoint_with_metadata(args.checkpoint)
    original_saved = torch.load(str(args.checkpoint),map_location='cpu')
    source_run = original_saved.get('run',{})
    del original_saved
    model = build_model(ROOT/'runtime/fcos_selftest_20261107/Heal-main',architecture=metadata['architecture'])
    model.load_state_dict(state,strict=True)
    model.cuda().eval()
    original = {name:value.detach().cpu().clone() for name,value in model.state_dict().items()}
    # HEAL shares Conv parameters across head levels. Include every state-dict
    # alias, otherwise loading a later unchanged alias would undo the average.
    parameter_names = {name for name,_ in model.named_parameters(remove_duplicate=False)}
    train,val = Samples(args.data,'train'),Samples(args.data,'val')
    report = dict(checkpoint=metadata,neighbors=[],data_manifest_sha256=sha(args.data/'manifest.json'),
        annotations_sha256=sha(args.data/'instances_val.json'),training_annotations_sha256=sha(args.data/'instances_train.json'),
        variants={},calibration=[],source_sha256=sha(__file__),
        scope='Frozen validation model-selection experiments; all BN calibration pixels are from train, without augmentation. No optimizer, final-test access, production activation or BPU inference. Frozen BN statistics are a hypothesis, not an established error cause.')
    started=time.monotonic()

    def save_variant(name):
        directory=out/name
        directory.mkdir()
        validation=evaluate(model,val,directory)
        model_state={key:value.detach().cpu().clone() for key,value in model.state_dict().items()}
        derived_run=copy.deepcopy(source_run)
        derived_run['post_training_variant']=dict(name=name,experiment=str(out),source_checkpoint_sha256=metadata['sha256'])
        path=directory/'checkpoint.pt'
        torch.save(dict(state_dict=model_state,epoch=0,classes=['cigarette','paper','leaf','stone','bottle','person'],
            validation=validation,run=derived_run),path)
        record=dict(validation=validation,selection_score=score(validation),checkpoint=str(path),checkpoint_sha256=sha(path))
        report['variants'][name]=record
        report['elapsed_s']=time.monotonic()-started
        (out/'comparison.json').write_text(json.dumps(report,indent=2))
        print(json.dumps(dict(variant=name,score=record['selection_score'],ap50={c:v['ap50']for c,v in validation['per_class'].items()})),flush=True)
        return model_state

    save_variant('original')
    # Average only learned floating-point parameters. Frozen statistics and
    # integer buffers must agree in the three neighboring checkpoints.
    totals={key:torch.zeros_like(value,dtype=torch.float64) for key,value in original.items() if key in parameter_names}
    for path in args.neighbors:
        candidate,info=checkpoint_with_metadata(path)
        if info['architecture']!=metadata['architecture'] or set(candidate)!=set(original):
            raise ValueError('Weight-mean architecture/state keys differ')
        for key,value in candidate.items():
            if value.shape!=original[key].shape or value.dtype!=original[key].dtype:
                raise ValueError('Weight-mean shape/dtype differs')
            if key in parameter_names:
                totals[key].add_(value.to(torch.float64))
            elif not torch.equal(value,original[key]):
                raise ValueError('Nonparameter buffers changed across neighbors')
        report['neighbors'].append(info)
    averaged={key:(totals[key]/len(args.neighbors)).to(value.dtype) if key in totals else value.clone() for key,value in original.items()}
    model.load_state_dict(averaged,strict=True)
    save_variant('neighbor_mean')

    # Prepare one deterministic, unique training-only sample set. The fixed
    # recipe covers every available class and includes reviewed negatives.
    rng=random.Random(20261108)
    selected=set()
    presence=[set(int(box[4])for box in train.boxes[row['id']])for row in train.rows]
    for category in range(6):
        candidates=[i for i,labels in enumerate(presence)if category in labels]
        rng.shuffle(candidates)
        selected.update(candidates[:min(64,len(candidates))])
    negatives=[i for i,labels in enumerate(presence)if not labels]
    rng.shuffle(negatives)
    selected.update(negatives[:16])
    if len(selected)>args.calibration_count:
        raise ValueError('Calibration count smaller than the fixed class reservations')
    remaining=[i for i in range(len(train))if i not in selected]
    rng.shuffle(remaining)
    selected.update(remaining[:args.calibration_count-len(selected)])
    indices=sorted(selected)
    rng.shuffle(indices)
    if len(indices)!=args.calibration_count:
        raise ValueError('Not enough unique training calibration images')
    report['calibration']=[dict(file_name=train.rows[i]['file_name'],image_id=train.rows[i]['id'],
        sha256=sha(train.root/train.rows[i]['file_name']),positive_classes=sorted(presence[i]))for i in indices]
    report['calibration_source_counts']=dict(collections.Counter(train.rows[i]['source']for i in indices))
    model.load_state_dict(original,strict=True)
    model.eval()
    momenta={}
    for module in model.modules():
        if isinstance(module,torch.nn.modules.batchnorm._BatchNorm):
            momenta[module]=module.momentum
            module.reset_running_stats()
            module.momentum=None
            module.train()
    loader=DataLoader(Subset(train,indices),batch_size=args.batch_size,num_workers=2,collate_fn=collate,pin_memory=True)
    for index,batch in enumerate(loader):
        model({'img':batch['img'].cuda(non_blocking=True)})
        if index%20==0:
            print('BN training-only calibration batch %d/%d'%(index+1,len(loader)),flush=True)
    for module,momentum in momenta.items():
        module.momentum=momentum
    model.eval()
    calibrated={key:value.detach().cpu().clone()for key,value in model.state_dict().items()}
    if not all(torch.equal(original[key],calibrated[key])for key in parameter_names):
        raise ValueError('BN-only calibration modified learned parameters')
    report['bn_only_parameters_exact']=True
    report['bn_modules']=len(momenta)
    for alpha in [.25,.5,1.]:
        mixed={key: value.clone()for key,value in original.items()}
        for key in mixed:
            if key.endswith(('running_mean','running_var')):
                mixed[key]=original[key]*(1-alpha)+calibrated[key]*alpha
            elif key.endswith('num_batches_tracked'):
                mixed[key]=calibrated[key].clone()
        model.load_state_dict(mixed,strict=True)
        save_variant('bn_blend_'+str(alpha))
    baseline=torch.load(str(ROOT/'runtime/fcos_selftest_20261107/train_v1/best.pt'),map_location='cpu')['validation']
    for candidate in report['variants'].values():
        candidate['eligible']=all(candidate['validation']['per_class'][c]['ap50']>=baseline['per_class'][c]['ap50']-.03 for c in ['leaf','stone','bottle','person'])
    selected_name=max((name for name,c in report['variants'].items()if c['eligible']),key=lambda name:report['variants'][name]['selection_score'])
    if selected_name=='original':
        shutil.copy2(args.checkpoint,out/'best.pt')
    else:
        shutil.copy2(report['variants'][selected_name]['checkpoint'],out/'best.pt')
    report.update(selected=selected_name,best_checkpoint_sha256=sha(out/'best.pt'),elapsed_s=time.monotonic()-started)
    (out/'comparison.json').write_text(json.dumps(report,indent=2))
    print('Selected validation candidate: '+selected_name,flush=True)


if __name__=='__main__':
    main()
