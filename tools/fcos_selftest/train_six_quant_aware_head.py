#!/usr/bin/env python3
"""Paired six-way head adaptation to actual quantized backbone features."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
import torch

from evaluate_six_logit_correction import predictions
from load_six_residual import load_folded_refiner
from train_native import ROOT, CLASSES

WORK=ROOT/'runtime/fcos_goal_20261108'


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--cache',type=Path,required=True);parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--cache-unit',default='autolabor-fcos-six-quant-feature-cache.service')
    parser.add_argument('--steps',type=int,default=1200);args=parser.parse_args()
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False);started=time.monotonic()
    run=dict(status='waiting_actual_paired_feature_cache',steps=args.steps,completed_steps=0,
        scope='Private head-only CUDA training, same6 labels, paired float-only and50%actual-BPU-feature training. Train targets only; fixed-val used for selection. No official plugin QAT claim, full HBM, final-test or vehicle acceptance.')
    def save():
        run['elapsed_s']=time.monotonic()-started;(out/'run.json').write_text(json.dumps(run,indent=2))
    try:
        while True:
            raw=subprocess.check_output(['systemctl','--user','show',args.cache_unit,'-p','MainPID','-p','ActiveState'],text=True)
            current=dict(row.split('=',1)for row in raw.splitlines());run['observed_cache_unit']=current;save()
            if current['ActiveState']not in['active','activating','deactivating']:break
            if current['MainPID']=='0'or not(Path('/proc')/current['MainPID']).exists():raise ValueError('Feature cache unit lacks its actual live process')
            time.sleep(10)
        cache=args.cache.resolve();manifest=json.loads((cache/'manifest.json').read_bytes());proof=json.loads((cache/'float_preparation.json').read_bytes())
        if (manifest['status']!='complete'or not manifest['all11111_original_bpu_logits_exact']
                or sha(cache/'features.npz')!=manifest['actual_features_sha256']
                or sha(cache/'float_preparation.json')!=manifest['float_preparation_sha256']
                or sha(cache/'float_train.npz')!=proof['float_train_sha256']or sha(cache/'float_validation.npz')!=proof['float_validation_sha256']
                or sha(cache/'train_rows.json')!=proof['train_rows_sha256']):raise ValueError('Actual clean train/val feature proof changed')
        data=WORK/'data_v19_eyad_extra'
        if sha(data/'manifest.json')!=proof['data_manifest_sha256']:raise ValueError('Actual source training version changed')
        for name,digest in proof['protected_split_sha256'].items():
            if sha(data/name)!=digest:raise ValueError('Protected split changed')
        rows=json.loads((cache/'train_rows.json').read_bytes())
        if any(row['split']!='train'for row in rows):raise ValueError('Only explicit train rows may reach optimizer')
        torch.manual_seed(20261108);torch.set_num_threads(2);torch.backends.cudnn.allow_tf32=False;torch.backends.cuda.matmul.allow_tf32=False
        train=np.load(cache/'float_train.npz');actual=np.load(cache/'features.npz');n=manifest['train_rows']
        targets=torch.from_numpy(train['targets'].copy()).cuda()
        if len(targets)!=n or len(rows)!=n or n!=manifest['positive_crops']+manifest['outside_crops']:
            raise ValueError('Actual train feature/target boundary differs')
        float_train=torch.from_numpy(train['features'].copy()).cuda();quant_train=torch.from_numpy(actual['features'][:n].copy()).cuda()
        positive=torch.nonzero(targets>=0,as_tuple=False).flatten();negative=torch.nonzero(targets<0,as_tuple=False).flatten()
        if not len(negative)or set(targets[positive].cpu().tolist())!=set(range(6)):raise ValueError('Six positive classes and explicit outliers required')
        network,_=load_folded_refiner(WORK/'ptq_six_residual/export/full_float_model.pt');prototype=network.classifier.cuda().eval();del network
        if not prototype.normalization_folded:raise ValueError('Original exported normalization must remain folded')
        for parameter in prototype.parameters():parameter.requires_grad_(True)
        initial={name:value.detach().clone()for name,value in prototype.state_dict().items()}
        representative=torch.stack([positive[torch.nonzero(targets[positive]==i,as_tuple=False)[0,0]]for i in range(6)])
        # Four real updates on disposable copies cover both feature domains,
        # all six labels and known-outside uniform exposure before the full run.
        smoke=[]
        for mode in['float_only','mixed_actual_bpu']:
            head=copy.deepcopy(prototype);optimizer=torch.optim.AdamW(head.parameters(),lr=.0002,weight_decay=.0001)
            for step in range(4):
                indices=representative.repeat(8);outside=negative[:48]
                inputs=float_train[indices]if mode=='float_only'else quant_train[indices]
                other=float_train[outside]if mode=='float_only'else quant_train[outside]
                optimizer.zero_grad(set_to_none=True)
                loss=torch.nn.functional.cross_entropy(head(inputs).flatten(1),targets[indices])-.5*head(other).flatten(1).log_softmax(1).mean()
                if not torch.isfinite(loss):raise ValueError('Nonfinite actual paired smoke loss')
                loss.backward();norm=torch.nn.utils.clip_grad_norm_(head.parameters(),10.)
                if not torch.isfinite(norm)or any(p.grad is None or not torch.isfinite(p.grad).all()for p in head.parameters()):
                    raise ValueError('Nonfinite actual paired head gradient')
                optimizer.step();smoke.append(dict(mode=mode,step=step+1,loss=float(loss.detach()),gradient_norm=float(norm)))
        (out/'actual_gradient_smoke.json').write_text(json.dumps(dict(status='passed',four_updates_per_domain=True,
            all_six_classes=True,explicit_known_outside=True,trace=smoke,cache_manifest_sha256=sha(cache/'manifest.json')),indent=2))
        heads={name:copy.deepcopy(prototype)for name in['float_only','mixed_actual_bpu']}
        if not all(torch.equal(v,initial[k])for model in heads.values()for k,v in model.state_dict().items()):
            raise ValueError('Paired head initialization differs after disposable smoke')
        validation=dict(floating_features=torch.from_numpy(np.load(cache/'float_validation.npz')['features']).cuda(),
            actual_bpu_features=torch.from_numpy(actual['features'][n:].copy()).cuda())
        prepared_dir=WORK/'six_residual_board_inputs';prepared=json.loads((prepared_dir/'evaluation.json').read_bytes())
        if sha(prepared_dir/'evaluation.json')!=proof['prepared_validation_sha256']:raise ValueError('Fixed actual validation proposals changed')
        proposals=json.loads((prepared_dir/'source_proposals.json').read_bytes())
        def evaluate(head,prefix):
            head.eval();reports={}
            with torch.no_grad():
                for domain,features in validation.items():
                    probability=[]
                    for start in range(0,len(features),128):probability.extend(head(features[start:start+128]).flatten(1).softmax(1).cpu().tolist())
                    values,_=predictions(prepared,proposals,[dict(probabilities=v)for v in probability],None)
                    path=out/(prefix+'_'+domain+'_predictions.json');path.write_text(json.dumps(values))
                    report_path=out/(prefix+'_'+domain+'_coco.json')
                    with(out/(prefix+'_'+domain+'_coco.log')).open('w')as log:
                        subprocess.run([sys.executable,str(ROOT/'tools/fcos_selftest/audit_operating_points.py'),
                            '--annotations',str(data/'instances_val.json'),'--predictions',str(path),'--output',str(report_path)],check=True,stdout=log,stderr=subprocess.STDOUT)
                    reports[domain]={k:v['coco_ap50']for k,v in json.loads(report_path.read_bytes())['per_class'].items()}
            return reports
        baseline=evaluate(prototype,'initial')
        expected=json.loads((prepared_dir/'float_coco.json').read_bytes())['per_class']
        if any(abs(baseline['floating_features'][name]-expected[name]['coco_ap50'])>1e-9 for name in CLASSES):
            raise ValueError('Original complete floating head COCO control differs')
        retention=json.loads((ROOT/'config/fcos_optimization_goal.json').read_bytes())['current_baseline']['validation_ap50']
        run.update(status='training',cache_manifest_sha256=sha(cache/'manifest.json'),data_manifest_sha256=proof['data_manifest_sha256'],
            source_full_model_sha256=proof['source_model_sha256'],source_sha256=sha(__file__),
            head_parameters=sum(p.numel()for p in prototype.parameters()),backbone_parameters_in_optimizer=0,
            normalization_folded=True,initial_evaluations=baseline,paired_initialization_exact=True,
            rule='Balanced6-class CE + .5 uniform known-outside CE, all head weights trainable,1e-4 squared anchor penalty. Same draws, float-only control versus independent50%actual-BPU-feature mixing. No feature noise is invented.',
            best_step=0,best_mode='original_reference');save()
        weights=torch.bincount(targets[positive]).float().reciprocal()[targets[positive]]
        optimizers={name:torch.optim.AdamW(model.parameters(),lr=.0002,weight_decay=.0001)for name,model in heads.items()}
        schedulers={name:torch.optim.lr_scheduler.CosineAnnealingLR(optimizer,T_max=args.steps,eta_min=.00001)for name,optimizer in optimizers.items()}
        generator=torch.Generator(device='cuda').manual_seed(20261108)
        def score(reports):
            focus=[reports[d][c]for d in reports for c in ['cigarette','paper']]
            return min(focus),sum(focus)/len(focus)
        best=score(baseline)
        for step in range(args.steps):
            draw=positive[torch.multinomial(weights,256,replacement=True,generator=generator)]
            outside=negative[torch.randint(len(negative),(128,),device='cuda',generator=generator)]
            mask=torch.rand((len(draw),1),device='cuda',generator=generator)<.5
            outside_mask=torch.rand((len(outside),1),device='cuda',generator=generator)<.5
            trace={}
            for name,model in heads.items():
                model.train();inputs=float_train[draw];other=float_train[outside]
                if name=='mixed_actual_bpu':
                    inputs=torch.where(mask,quant_train[draw],inputs);other=torch.where(outside_mask,quant_train[outside],other)
                optimizer=optimizers[name];optimizer.zero_grad(set_to_none=True)
                ce=torch.nn.functional.cross_entropy(model(inputs).flatten(1),targets[draw]);uniform=-.5*model(other).flatten(1).log_softmax(1).mean()
                anchor=1e-4*sum((p-initial[k]).square().sum()for k,p in model.named_parameters())
                loss=ce+uniform+anchor
                if not torch.isfinite(loss):raise ValueError('Nonfinite actual paired adaptation loss')
                loss.backward();norm=torch.nn.utils.clip_grad_norm_(model.parameters(),10.)
                if not torch.isfinite(norm):raise ValueError('Nonfinite actual adaptation gradient')
                optimizer.step();schedulers[name].step();trace[name]=dict(positive_ce=float(ce.detach()),outside_ce=float(uniform.detach()),gradient_norm=float(norm))
            if step%100==0:print(json.dumps(dict(step=step+1,losses=trace)),flush=True)
            if(step+1)%300==0 or step+1==args.steps:
                for name,model in heads.items():
                    prefix=name+'_%04d'%(step+1);reports=evaluate(model,prefix)
                    eligible=all(reports[d][c]>=baseline[d][c]for d in reports for c in['cigarette','paper'])
                    eligible=eligible and all(reports[d][c]>=retention[c]-.03 for d in reports for c in CLASSES[2:])
                    checkpoint=dict(state_dict={k:v.detach().cpu().clone()for k,v in model.state_dict().items()},model_kind='six_residual_quant_feature_head',
                        normalization_folded=True,width=96,classes=CLASSES,step=step+1,training_mode=name,validation=reports,run=copy.deepcopy(run))
                    torch.save(checkpoint,out/(prefix+'.pt'))
                    if eligible and score(reports)>best:
                        best=score(reports);run.update(best_step=step+1,best_mode=name,best_evaluations=reports);torch.save(checkpoint,out/'best.pt')
                    print(json.dumps(dict(step=step+1,mode=name,eligible=eligible,evaluations=reports)),flush=True)
                run['completed_steps']=step+1;save()
        run['status']='training_complete';save()
    except Exception as error:run.update(status='failed',error=repr(error));save();raise
    finally:(out/'source.py').write_bytes(Path(__file__).read_bytes())


if __name__=='__main__':main()
