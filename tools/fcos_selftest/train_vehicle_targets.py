#!/usr/bin/env python3
"""Fine-tune FCOS on supplied target objects with original-data replay."""
import argparse
import collections
import copy
import hashlib
import json
import logging
from pathlib import Path
import random
import subprocess
import sys
import time

import cv2
import numpy as np
import torch
from torch.utils.data import DataLoader, WeightedRandomSampler

from native_float import build_model, checkpoint_with_metadata, training_losses, supervised_loss
from train_native import ROOT, CLASSES, collate, device_batch, save_checkpoint
from train_resolution import ResolutionSamples, evaluate


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def write(path, value):
    Path(path).write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n')


def sampler_weights(samples, local_fraction):
    priorities = [3., 3., 1., 1., 1., 2.]
    presence = [set(int(box[4]) for box in samples.boxes[row['id']]) for row in samples.rows]
    domains = [row.get('source_domain') == 'vehicle_20261108' for row in samples.rows]
    weights = np.zeros(len(samples), np.float64)
    for local, mass in [(True, local_fraction), (False, 1-local_fraction)]:
        indices = [i for i, value in enumerate(domains) if value == local]
        counts = collections.Counter(c for i in indices for c in presence[i])
        negative = sum(not presence[i] for i in indices)
        for i in indices:
            weights[i] = sum(priorities[c]/counts[c] for c in presence[i]) if presence[i] else .5/max(1, negative)
        total = sum(weights[i] for i in indices)
        if not indices or total <= 0:
            raise ValueError('Both actual supplied train and original replay domains required')
        weights[indices] *= mass/total
    return weights


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--init-checkpoint', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--epochs', type=int, default=12)
    parser.add_argument('--epoch-samples', type=int, default=1200)
    parser.add_argument('--size', type=int, choices=[896,1280], default=1280)
    parser.add_argument('--batch-size', type=int, default=2)
    parser.add_argument('--workers', type=int, default=2)
    parser.add_argument('--lr', type=float, default=.00005)
    parser.add_argument('--local-fraction', type=float, default=.65)
    parser.add_argument('--smoke-steps', type=int, default=0)
    args = parser.parse_args()
    if not 0 < args.local_fraction < 1 or min(args.epochs,args.epoch_samples,args.batch_size,args.lr) <= 0:
        raise ValueError('Expected positive recipe parameters and mixed domains')
    data, out = args.data.resolve(), args.output.resolve()
    manifest = json.loads((data/'manifest.json').read_bytes())
    if (not manifest['training_eligible'] or not manifest['supplied_scene_splits_preserved']
            or (data/'REVOCATION.json').exists() or sha(data/'instances_train.json') != manifest['train_annotations_sha256']):
        raise ValueError('Audited supplied target-object training data required')
    def verify_boundaries():
        for name,digest in manifest['preserved_split_sha256'].items():
            if sha(data/name) != digest:
                raise ValueError('Original fixed evaluation annotation changed')
        if sha(data/'instances_vehicle_val.json') != manifest['vehicle_val_annotations_sha256']:
            raise ValueError('Supplied validation annotation changed')
    verify_boundaries()
    out.mkdir(parents=True,exist_ok=False)
    logging.getLogger().setLevel(logging.WARNING)
    torch.set_num_threads(4);cv2.setNumThreads(1)
    torch.backends.cudnn.allow_tf32=False;torch.backends.cuda.matmul.allow_tf32=False
    random.seed(20261108);np.random.seed(20261108);torch.manual_seed(20261108)
    state,initialization = checkpoint_with_metadata(args.init_checkpoint)
    if initialization['architecture'] != 'official':
        raise ValueError('Retain actual official FCOS architecture for nash-m export')
    model = build_model(ROOT/'runtime/fcos_selftest_20261107/Heal-main')
    model.load_state_dict(state,strict=True);model.cuda()
    train = ResolutionSamples(data,'train',args.size,augment=True)
    public = ResolutionSamples(data,'val',args.size)
    vehicle = ResolutionSamples(data,'vehicle_val',args.size)
    sources = [Path(__file__),Path(__file__).with_name('train_resolution.py'),Path(__file__).with_name('train_native.py'),
               Path(__file__).with_name('native_float.py'),ROOT/'distribution/j6m_bpu_navigation/surround/fcos_decode.py']
    source_records=[]
    for path in sources:
        relative=path.resolve().relative_to(ROOT);destination=out/'source'/relative
        destination.parent.mkdir(parents=True,exist_ok=True);destination.write_bytes(path.read_bytes())
        source_records.append(dict(path=str(relative),sha256=sha(path)))
    write(out/'source_manifest.json',source_records)
    if args.smoke_steps:
        if args.smoke_steps != 4 or args.batch_size != 2:
            raise ValueError('Actual smoke uses four paired updates over all five supplied classes plus person replay')
        local = {c:[i for i,row in enumerate(train.rows) if row.get('source_domain')=='vehicle_20261108'
                    and c in row['supervised_classes']] for c in range(5)}
        person = next(i for i,row in enumerate(train.rows) if row.get('source_domain')!='vehicle_20261108'
                      and any(int(box[4])==5 for box in train.boxes[row['id']]))
        draw = [local[0][0],local[1][0],local[2][0],local[3][0],local[4][0],person,local[0][1],local[1][1]]
        sampler=draw
    else:
        weights=sampler_weights(train,args.local_fraction)
        write(out/'sampling.json',dict(local_fraction=float(sum(w for w,row in zip(weights,train.rows)
            if row.get('source_domain')=='vehicle_20261108')),original_fraction=1-args.local_fraction,
            local_images=sum(row.get('source_domain')=='vehicle_20261108' for row in train.rows),
            replay_images=sum(row.get('source_domain')!='vehicle_20261108' for row in train.rows),
            class_priorities=[3,3,1,1,1,2],known_outside_total_priority=.5,weights_sha256=hashlib.sha256(weights.tobytes()).hexdigest()))
        sampler=WeightedRandomSampler(weights,args.epoch_samples,replacement=True)
    loader=DataLoader(train,batch_size=args.batch_size,sampler=sampler,num_workers=args.workers,collate_fn=collate,pin_memory=True)
    modules=training_losses(tuple(model.head.out_strides))
    optimizer=torch.optim.AdamW([dict(params=model.backbone.parameters(),lr=args.lr*.2),
        dict(params=model.neck.parameters(),lr=args.lr*.5),dict(params=model.head.parameters(),lr=args.lr)],weight_decay=.0001)
    scheduler=torch.optim.lr_scheduler.CosineAnnealingLR(optimizer,T_max=args.epochs,eta_min=args.lr*.01)
    started=time.monotonic();steps=0
    run=dict(status='initializing',args={k:str(v) if isinstance(v,Path)else v for k,v in vars(args).items()},
        classes=CLASSES,architecture='official',input_size=args.size,initialization=initialization,
        data_manifest_sha256=sha(data/'manifest.json'),source_manifest_sha256=sha(out/'source_manifest.json'),
        scope='Target physical-object adaptation. Train-only supplied pictures plus original replay; two validation reports, sealed original and supplied tests untouched. No production activation/ROS/cameras/vehicle control.',
        selection='Keep separate best_target(min local focus AP50,then local5mean) and best_balanced(same,plus public focus no more than.03 below initialization). Both retain original four classes within.03 of original baseline.',
        recipe='Official architecture FP32 AdamW, fixed BN statistics, existing40%native crops/horizontal flip/mild lighting. .65 supplied/.35 original replay; known-class masks and existing exclusive-positive loss retained.',
        person_is_trash=False)
    def save_run():
        run['elapsed_s']=time.monotonic()-started;write(out/'run.json',run)
    def evaluate_pair(prefix):
        reports={}
        for name,samples in [('public',public),('vehicle',vehicle)]:
            fast,predictions=evaluate(model,samples,args.workers)
            prediction_path=out/(prefix+'_'+name+'_predictions.json');write(prediction_path,predictions)
            annotation=data/('instances_val.json' if name=='public' else 'instances_vehicle_val.json')
            report_path=out/(prefix+'_'+name+'_coco.json')
            with (out/(prefix+'_'+name+'_coco.log')).open('w') as log:
                subprocess.run([sys.executable,str(ROOT/'tools/fcos_selftest/audit_operating_points.py'),
                    '--annotations',str(annotation),'--predictions',str(prediction_path),'--output',str(report_path)],
                    check=True,stdout=log,stderr=subprocess.STDOUT)
            actual=json.loads(report_path.read_bytes())
            reports[name]=dict(fast=fast,ap50={k:v['coco_ap50']for k,v in actual['per_class'].items()},
                               report=str(report_path),report_sha256=sha(report_path))
        verify_boundaries();return reports
    def score(reports):
        v=reports['vehicle']['ap50'];return min(v['cigarette'],v['paper']),sum(v[c]for c in CLASSES[:5])/5
    baseline_other=json.loads((ROOT/'config/fcos_optimization_goal.json').read_bytes())['current_baseline']['validation_ap50']
    save_run();best_target=best_balanced=(-1.,-1.)
    initial=None
    if not args.smoke_steps:
        run['status']='baseline_evaluation';save_run();initial=evaluate_pair('baseline')
        write(out/'baseline.json',initial);best_target=best_balanced=score(initial)
        for name in ['best_target.pt','best_balanced.pt']:
            save_checkpoint(out/name,state_dict=model.state_dict(),epoch=0,classes=CLASSES,validation=initial,run=copy.deepcopy(run))
        print(json.dumps(dict(stage='initial_validation',ap50={k:v['ap50']for k,v in initial.items()})),flush=True)
    run['status']='training';save_run();smoke=[]
    for epoch in range(1,args.epochs+1):
        model.train()
        for module in model.modules():
            if isinstance(module,torch.nn.modules.batchnorm._BatchNorm):module.eval()
        totals=collections.Counter();sample_counts=collections.Counter();epoch_start=time.monotonic()
        for batch_index,batch in enumerate(loader):
            for row in batch['rows']:
                source=train.rows[row['index']];sample_counts['vehicle' if source.get('source_domain')=='vehicle_20261108' else 'replay']+=1
            gpu,supervision=device_batch(batch);optimizer.zero_grad(set_to_none=True)
            outputs=model({'img':gpu['img']})
            if args.smoke_steps:
                for logits in outputs[0]:logits.retain_grad()
                targets=modules[0](gpu,outputs)[0]
            values=supervised_loss(outputs,gpu,supervision,modules,exclusive_positives=True)
            loss=sum(values.values())
            if not torch.isfinite(loss):raise ValueError('Nonfinite actual target training loss')
            loss.backward()
            if args.smoke_steps:
                positive=(targets['target']>=0)&(targets['target']<6)&(targets['weight']>0)
                grad=torch.cat([v.grad.permute(0,2,3,1).reshape(len(batch['rows']),-1,6) for v in outputs[0]],dim=1)
                unknown=(supervision[:,None,:]==0).expand_as(grad).reshape(-1,6)&(~positive[:,None])
                masked=grad.reshape(-1,6)[unknown]
                error=float(masked.abs().max()) if masked.numel() else 0.
                if error!=0.:raise ValueError('Unannotated background class received a training gradient')
                finite=[p.grad for p in model.parameters() if p.grad is not None]
                if not finite or not all(torch.isfinite(g).all() for g in finite):raise ValueError('Missing/nonfinite actual parameter gradients')
            norm=torch.nn.utils.clip_grad_norm_(model.parameters(),10.)
            if not torch.isfinite(norm):raise ValueError('Nonfinite gradient norm')
            optimizer.step();steps+=1
            for k,v in values.items():totals[k]+=float(v.detach())
            if args.smoke_steps:
                smoke.append(dict(step=steps,images=[train.rows[row['index']]['file_name']for row in batch['rows']],
                    labels=[v.tolist()for v in batch['gt_classes']],supervision=batch['supervision'].tolist(),
                    finite_gradient_tensors=len(finite),unknown_background_class_gradient_max=error,gradient_norm=float(norm)))
            if batch_index%25==0 or args.smoke_steps:
                print(json.dumps(dict(epoch=epoch,batch=batch_index,steps=steps,loss=float(loss.detach()),
                    components={k:float(v.detach())for k,v in values.items()},sample_counts=dict(sample_counts),
                    elapsed_s=time.monotonic()-started)),flush=True)
            if args.smoke_steps and steps>=args.smoke_steps:
                run.update(status='smoke_passed',steps=steps,records=smoke,actual_new_photos=7,replay_person_photos=1,
                           all6_class_gradients_checked=True,peak_cuda_bytes=torch.cuda.max_memory_allocated());save_run();return
        scheduler.step();reports=evaluate_pair('epoch_%02d'%epoch)
        public_ap=reports['public']['ap50']
        retained=all(public_ap[c]>=baseline_other[c]-.03 for c in CLASSES[2:])
        balanced=retained and all(public_ap[c]>=initial['public']['ap50'][c]-.03 for c in CLASSES[:2])
        candidate=score(reports);record=dict(epoch=epoch,seconds=time.monotonic()-epoch_start,
            loss={k:v/len(loader)for k,v in totals.items()},sample_counts=dict(sample_counts),validation=reports,
            retains_public_other_four=retained,retains_public_focus=balanced,selection_score=candidate)
        checkpoint=dict(state_dict=model.state_dict(),epoch=epoch,classes=CLASSES,validation=reports,run=copy.deepcopy(run))
        save_checkpoint(out/('epoch_%02d.pt'%epoch),**checkpoint)
        save_checkpoint(out/'last.pt',optimizer=optimizer.state_dict(),scheduler=scheduler.state_dict(),**checkpoint)
        if retained and candidate>best_target:
            best_target=candidate;save_checkpoint(out/'best_target.pt',**checkpoint);run['best_target_epoch']=epoch
        if balanced and candidate>best_balanced:
            best_balanced=candidate;save_checkpoint(out/'best_balanced.pt',**checkpoint);run['best_balanced_epoch']=epoch
        with (out/'epochs.jsonl').open('a')as stream:stream.write(json.dumps(record)+'\n')
        run.update(completed_epochs=epoch,best_target_score=best_target,best_balanced_score=best_balanced);save_run()
        print(json.dumps(dict(epoch=epoch,ap50={k:v['ap50']for k,v in reports.items()},retained=retained,balanced=balanced)),flush=True)
    run['status']='float_training_complete';save_run()


if __name__=='__main__':main()
