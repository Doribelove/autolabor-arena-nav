#!/usr/bin/env python3
"""Single-GPU float finetuning of the actual HEAL FCOS modules.

The deployment input contract is normalized NV12 planes expanded to YUV444.
Quantization and a J6M comparison remain separate from float training.
"""
import argparse
import collections
import hashlib
import json
import logging
import math
import os
from pathlib import Path
import random
import sys
import time

import cv2
import numpy as np
import torch
from torch.utils.data import DataLoader,Dataset,WeightedRandomSampler

from native_float import build_model,load_pretrained,checkpoint_state,training_losses,supervised_loss
from prepare_dpx import CLASSES,ROOT
sys.path.insert(0,str(ROOT/'distribution/j6m_bpu_navigation'))
from surround.fcos_decode import decode


def nv12_tensor(bgr):
    """Same OpenCV I420 conversion as the production JPEG->NV12 worker."""
    h,w=bgr.shape[:2]
    planar=cv2.cvtColor(bgr,cv2.COLOR_BGR2YUV_I420).reshape(-1)
    y=planar[:h*w].reshape(h,w)
    u=planar[h*w:h*w*5//4].reshape(h//2,w//2).repeat(2,0).repeat(2,1)
    v=planar[h*w*5//4:].reshape(h//2,w//2).repeat(2,0).repeat(2,1)
    return torch.from_numpy((np.stack([y,u,v]).astype(np.float32)-128.)/128.)


class Samples(Dataset):
    def __init__(self,root,split,augment=False,focus=False):
        self.root=Path(root);self.augment=augment;self.focus=focus
        doc=json.loads((self.root/('instances_'+split+'.json')).read_text())
        self.rows=doc['images'];self.boxes=collections.defaultdict(list)
        for a in doc['annotations']:
            x,y,w,h=a['bbox'];self.boxes[a['image_id']].append([x,y,x+w,y+h,a['category_id']-1])
        self.cache=self.root/'resized896';self.cache.mkdir(exist_ok=True)

    def __len__(self):return len(self.rows)

    def __getitem__(self,index):
        row=self.rows[index];cache=self.cache/(Path(row['file_name']).stem+'.png')
        scale=min(896./row['width'],896./row['height'])
        w,h=round(row['width']*scale),round(row['height']*scale)
        if cache.exists():image=cv2.imread(str(cache))
        else:
            original=cv2.imread(str(self.root/row['file_name']))
            if original is None:raise ValueError(row['file_name'])
            image=cv2.resize(original,(w,h),interpolation=cv2.INTER_LINEAR)
            temp=cache.with_name(cache.stem+'.'+str(os.getpid())+'.png')
            cv2.imwrite(str(temp),image);os.replace(temp,cache)
        boxes=np.asarray(self.boxes[row['id']],dtype=np.float32).reshape(-1,5).copy()
        boxes[:,:4]*=np.array([w/row['width'],h/row['height']]*2)
        if self.augment:
            focused=bool(self.focus and len(boxes)and np.isin(boxes[:,4],[0,1]).any())
            if len(boxes) and random.random()<(.7 if focused else .4):
                # Source-resolution crops preserve cigarette detail and create
                # usable FCOS positive grid points for tiny original boxes.
                original=cv2.imread(str(self.root/row['file_name']))
                raw=np.asarray(self.boxes[row['id']],dtype=np.float32).reshape(-1,5).copy()
                choices=raw[np.isin(raw[:,4],[0,1])]if focused else raw
                chosen=random.choice(choices);cx,cy=(chosen[:2]+chosen[2:4])/2
                side=min(row['width'],row['height'])*random.uniform(.35,.75)
                if focused:
                    short=min(chosen[2]-chosen[0],chosen[3]-chosen[1])
                    side=min(min(row['width'],row['height']),max(96.,short*896/random.uniform(16,48)))
                x0=max(0,min(row['width']-int(side),int(cx-side*random.uniform(.25,.75))))
                y0=max(0,min(row['height']-int(side),int(cy-side*random.uniform(.25,.75))))
                x1=min(row['width'],x0+int(side));y1=min(row['height'],y0+int(side))
                raw[:,[0,2]]=np.clip(raw[:,[0,2]]-x0,0,x1-x0)
                raw[:,[1,3]]=np.clip(raw[:,[1,3]]-y0,0,y1-y0)
                raw=raw[((raw[:,2]-raw[:,0])>=2)&((raw[:,3]-raw[:,1])>=2)]
                image=cv2.resize(original[y0:y1,x0:x1],(896,896),interpolation=cv2.INTER_LINEAR)
                boxes=raw;boxes[:,:4]*=np.array([896/(x1-x0),896/(y1-y0)]*2);w=h=896
            if random.random()<.5:
                image=np.ascontiguousarray(image[:,::-1]);boxes[:,[0,2]]=w-boxes[:,[2,0]]
            if random.random()<.7:
                hsv=cv2.cvtColor(image,cv2.COLOR_BGR2HSV).astype(np.float32)
                hsv[:,:,1]*=random.uniform(.8,1.2);hsv[:,:,2]*=random.uniform(.8,1.2)
                image=cv2.cvtColor(np.clip(hsv,0,255).astype(np.uint8),cv2.COLOR_HSV2BGR)
        padded=np.zeros((896,896,3),np.uint8);padded[:h,:w]=image
        supervised=torch.zeros(6);supervised[row['supervised_classes']]=1
        return dict(img=nv12_tensor(padded),boxes=torch.from_numpy(boxes[:,:4]),
            labels=torch.from_numpy(boxes[:,4].astype(np.int64)),supervised=supervised,
            index=index,scale=[w/row['width'],h/row['height']],size=[w,h])


def collate(rows):
    return dict(img=torch.stack([r['img']for r in rows]),
        gt_bboxes=[r['boxes']for r in rows],gt_classes=[r['labels']for r in rows],
        supervision=torch.stack([r['supervised']for r in rows]),rows=rows)


def device_batch(batch):
    return ({'img':batch['img'].cuda(non_blocking=True),
        'gt_bboxes':[x.cuda(non_blocking=True)for x in batch['gt_bboxes']],
        'gt_classes':[x.cuda(non_blocking=True)for x in batch['gt_classes']]},
        batch['supervision'].cuda(non_blocking=True))


def overlap(box,boxes):
    if not len(boxes):return np.zeros(0)
    lo=np.maximum(box[:2],boxes[:,:2]);hi=np.minimum(box[2:],boxes[:,2:])
    inter=np.maximum(hi-lo,0).prod(1)
    return inter/np.maximum(1e-8,(box[2:]-box[:2]).prod()+(boxes[:,2:]-boxes[:,:2]).prod(1)-inter)


def metrics(dataset,predictions):
    result={}
    for c,name in enumerate(CLASSES):
        gt={i:np.array([b[:4]for b in dataset.boxes[row['id']]if b[4]==c],dtype=float).reshape(-1,4)
            for i,row in enumerate(dataset.rows)if c in row['supervised_classes']}
        total=sum(map(len,gt.values()));aps=[];operating=None
        ranked=sorted([(p['confidence'],i,np.array(p['bbox_original']))for i,ps in enumerate(predictions)
            if i in gt for p in ps if p['class_id']==c],key=lambda x:-x[0])
        for threshold in np.linspace(.5,.95,10):
            used={i:set()for i in gt};tp=[];fp=[]
            for score,i,box in ranked:
                ious=overlap(box,gt[i]);j=int(ious.argmax())if len(ious)else -1
                hit=j>=0 and ious[j]>=threshold and j not in used[i]
                if hit:used[i].add(j)
                tp.append(int(hit));fp.append(int(not hit))
            tp=np.cumsum(tp);fp=np.cumsum(fp)
            recall=tp/max(1,total);precision=tp/np.maximum(tp+fp,1)
            aps.append(float(np.mean([max(precision[recall>=r],default=0)for r in np.linspace(0,1,101)])))
            if threshold==.5:
                n=sum(score>=.4 for score,_,_ in ranked)
                operating=dict(confidence=.4,tp=int(tp[n-1])if n else 0,fp=int(fp[n-1])if n else 0,
                    recall=float(recall[n-1])if n else 0.,precision=float(precision[n-1])if n else 0.)
        result[name]=dict(objects=total,ap50=aps[0]if total else None,ap50_95=float(np.mean(aps))if total else None,operating=operating)
    return dict(per_class=result,mean_ap50=float(np.mean([v['ap50']for v in result.values()if v['ap50']is not None])),
        mean_ap50_95=float(np.mean([v['ap50_95']for v in result.values()if v['ap50_95']is not None])),
        scope='Source-supervised classes only; grouped public validation, not vehicle test accuracy')


@torch.no_grad()
def evaluate(model,dataset,workers=2):
    model.eval();predictions=[]
    for batch in DataLoader(dataset,batch_size=1,num_workers=workers,collate_fn=collate):
        outputs=model({'img':batch['img'].cuda()})
        raw=[v[0].float().cpu().numpy()for group in outputs for v in group]
        ps=decode(raw,min_confidence=.05,strides=tuple(model.head.out_strides))
        row=batch['rows'][0];sx,sy=row['scale'];w,h=row['size']
        for p in ps:
            box=np.array(p['bbox_model_px']);box[[0,2]]=np.clip(box[[0,2]],0,w)/sx;box[[1,3]]=np.clip(box[[1,3]],0,h)/sy
            p['bbox_original']=box.tolist()
        predictions.append(ps)
    return metrics(dataset,predictions)


def save_checkpoint(path,**values):
    temp=path.with_suffix('.tmp');torch.save(values,temp);os.replace(temp,path)


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--source',type=Path,default=ROOT/'runtime/fcos_selftest_20261107/Heal-main')
    p.add_argument('--data',type=Path,default=ROOT/'runtime/fcos_selftest_20261107/data/selftest6')
    p.add_argument('--pretrained',type=Path,default=ROOT/'runtime/fcos_selftest_20261107/pretrained/float-checkpoint-best.pth.tar')
    p.add_argument('--output',type=Path,required=True);p.add_argument('--epochs',type=int,default=20)
    p.add_argument('--batch-size',type=int,default=2);p.add_argument('--workers',type=int,default=2)
    p.add_argument('--lr',type=float,default=.0002);p.add_argument('--smoke-steps',type=int,default=0)
    p.add_argument('--amp',action='store_true',help='Optional FP16; FP32 is the default baseline')
    p.add_argument('--init-checkpoint',type=Path,help='Continue from six-class float weights with a fresh optimizer')
    p.add_argument('--focus',action='store_true',help='Prioritize paper/cigarettes and known-object class separation')
    p.add_argument('--epoch-samples',type=int,default=0)
    p.add_argument('--exclude-sources',default='',help='Comma-separated source names for controlled data ablations')
    p.add_argument('--legacy-crops',action='store_true',help='Keep v1 crop geometry while retaining focus sampling/loss for an ablation')
    p.add_argument('--architecture',choices=['official','p2_lateral'],default='official')
    p.add_argument('--known-center-negative-fraction',type=float,default=0.,help='Optional partial-label ablation: supervise competing classes inside central fraction of known boxes; default unchanged')
    args=p.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    if not 0<=args.known_center_negative_fraction<=1:raise ValueError('Expected center fraction in [0,1]')
    if args.architecture!='official'and not args.init_checkpoint:
        raise ValueError('A P2 run requires a converted six-class checkpoint from probe_p2.py')
    if (args.output/'last.pt').exists():raise ValueError('Use a fresh output directory; existing weights are preserved')
    source_records=[]
    for name in ['tools/fcos_selftest/train_native.py','tools/fcos_selftest/native_float.py','tools/fcos_selftest/native_p2.py','tools/fcos_selftest/prepare_dpx.py',
                 'distribution/j6m_bpu_navigation/surround/fcos_decode.py']:
        path=ROOT/name;destination=args.output/'source'/name;destination.parent.mkdir(parents=True,exist_ok=True)
        content=path.read_bytes();destination.write_bytes(content)
        source_records.append(dict(path=name,sha256=hashlib.sha256(content).hexdigest()))
    (args.output/'source_manifest.json').write_text(json.dumps(source_records,indent=2))
    torch.set_num_threads(2);cv2.setNumThreads(1)
    random.seed(20261107);np.random.seed(20261107);torch.manual_seed(20261107)
    logging.getLogger().setLevel(logging.WARNING)
    model=build_model(args.source,architecture=args.architecture)
    if args.init_checkpoint:
        model.load_state_dict(checkpoint_state(args.init_checkpoint),strict=True)
        transfer=dict(source_classes=6,classes=6,checkpoint=str(args.init_checkpoint),checkpoint_sha256=hashlib.sha256(args.init_checkpoint.read_bytes()).hexdigest())
    else:transfer=load_pretrained(model,args.pretrained)
    model.cuda()
    losses=training_losses(tuple(model.head.out_strides))
    train=Samples(args.data,'train',augment=True,focus=args.focus and not args.legacy_crops);val=Samples(args.data,'val')
    if args.exclude_sources:
        excluded=set(args.exclude_sources.split(','));train.rows=[r for r in train.rows if r['source']not in excluded]
        if not train.rows:raise ValueError('No training images after source exclusion')
    source_counts=collections.Counter(r['source']for r in train.rows)
    # Balance four sources. TACO jointly supervises three classes.
    mass={'taco':.5,'foda':1/6,'roadgarbage':1/6,'penn':1/6}
    if args.focus:
        presence=[set(int(b[4])for b in train.boxes[r['id']])for r in train.rows]
        source_factors=[.2 if r['source']=='cigaux'else 1. for r in train.rows]
        counts=collections.Counter()
        for labels,factor in zip(presence,source_factors):
            for c in labels:counts[c]+=factor
        priorities=[3.,3.,1.,1.,1.,1.];negatives=sum(not s for s in presence)
        weights=[sum(priorities[c]*factor/counts[c]for c in labels)if labels else 1./max(1,negatives)
            for labels,factor in zip(presence,source_factors)]
    else:weights=[mass[r['source']]/source_counts[r['source']]for r in train.rows]
    sampler=WeightedRandomSampler(weights,args.epoch_samples or len(train),replacement=True)
    if args.smoke_steps:
        representatives=[next(i for i,r in enumerate(train.rows)if any(b[4]==c for b in train.boxes[r['id']]))for c in range(6)]
        if args.focus:
            for c,source in [(0,'cigaux'),(1,'click')]:
                representatives[c]=next((i for i,r in enumerate(train.rows)if r['source']==source and any(b[4]==c for b in train.boxes[r['id']])),representatives[c])
            negative=next((i for i,r in enumerate(train.rows)if not train.boxes[r['id']]),None)
            if negative is not None:representatives.append(negative)
        sampler=(representatives*math.ceil(args.smoke_steps*args.batch_size/len(representatives)))[:args.smoke_steps*args.batch_size]
    loader=DataLoader(train,batch_size=args.batch_size,sampler=sampler,num_workers=args.workers,
        collate_fn=collate,pin_memory=True,drop_last=False)
    optimizer=torch.optim.AdamW([dict(params=model.backbone.parameters(),lr=args.lr*.1),
        dict(params=model.neck.parameters(),lr=args.lr*.5),dict(params=model.head.parameters(),lr=args.lr)],weight_decay=.0001)
    scheduler=torch.optim.lr_scheduler.CosineAnnealingLR(optimizer,T_max=args.epochs,eta_min=args.lr*.01)
    scaler=torch.cuda.amp.GradScaler(enabled=args.amp,init_scale=128.);best=-1.;start=time.monotonic();steps=0
    run=dict(args={k:str(v)if isinstance(v,Path)else v for k,v in vars(args).items()},transfer=transfer,
        classes=CLASSES,data_manifest_sha256=hashlib.sha256((args.data/'manifest.json').read_bytes()).hexdigest(),
        preprocessing='top-left aspect resize, black BGR pad, OpenCV I420, nearest UV expansion, (YUV-128)/128',
        augmentation='70% object-scale crops for focus classes, 40% for others'if args.focus and not args.legacy_crops else '40% source-resolution crops, horizontal flip, mild saturation/brightness; no validation augmentation',
        exclusive_positive_supervision=args.focus,
        effective_source_images=dict(source_counts),
        training_script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        environment=dict(python=sys.version,torch=torch.__version__,cuda=torch.version.cuda,numpy=np.__version__,opencv=cv2.__version__,
            cudnn_allow_tf32=torch.backends.cudnn.allow_tf32,matmul_allow_tf32=torch.backends.cuda.matmul.allow_tf32),
        source_supervision=True,hardware=torch.cuda.get_device_name(),status='running')
    (args.output/'run.json').write_text(json.dumps(run,indent=2))
    print(json.dumps(run),flush=True)
    def score(validation):
        focus=np.mean([validation['per_class'][CLASSES[c]]['ap50']for c in (0,1)])
        return float(.5*validation['mean_ap50']+.5*focus)if args.focus else validation['mean_ap50']
    if args.init_checkpoint and not args.smoke_steps:
        baseline=evaluate(model,val,args.workers);best=score(baseline)
        (args.output/'baseline.json').write_text(json.dumps(baseline,indent=2))
        save_checkpoint(args.output/'best.pt',state_dict=model.state_dict(),epoch=0,classes=CLASSES,validation=baseline,run=run)
    for epoch in range(args.epochs):
        model.train()
        # Fine-tuning at batch size 2: retain pretrained BN running statistics.
        for module in model.modules():
            if isinstance(module,torch.nn.modules.batchnorm._BatchNorm):module.eval()
        totals=collections.Counter();epoch_start=time.monotonic()
        for batch_index,batch in enumerate(loader):
            data,supervision=device_batch(batch);optimizer.zero_grad(set_to_none=True)
            with torch.cuda.amp.autocast(enabled=args.amp):predictions=model({'img':data['img']})
            values=supervised_loss(predictions,data,supervision,losses,exclusive_positives=args.focus,
                known_center_negative_fraction=args.known_center_negative_fraction);loss=sum(values.values())
            if not torch.isfinite(loss):raise RuntimeError('Non-finite loss: '+str(values))
            scaler.scale(loss).backward();scaler.unscale_(optimizer)
            norm=torch.nn.utils.clip_grad_norm_(model.parameters(),10.)
            if not torch.isfinite(norm):raise RuntimeError('Non-finite gradient')
            scaler.step(optimizer);scaler.update();steps+=1
            for k,v in values.items():totals[k]+=float(v.detach())
            if batch_index%20==0 or args.smoke_steps:
                print(json.dumps(dict(epoch=epoch+1,batch=batch_index,steps=steps,loss=float(loss.detach()),
                    components={k:float(v.detach())for k,v in values.items()},gradient_norm=float(norm),
                    elapsed_s=time.monotonic()-start,peak_cuda_bytes=torch.cuda.max_memory_allocated())),flush=True)
            if args.smoke_steps and steps>=args.smoke_steps:
                run.update(status='smoke_passed',steps=steps,elapsed_s=time.monotonic()-start)
                (args.output/'run.json').write_text(json.dumps(run,indent=2));return
        scheduler.step()
        validation=evaluate(model,val,args.workers)
        record=dict(epoch=epoch+1,seconds=time.monotonic()-epoch_start,loss={k:v/len(loader)for k,v in totals.items()},validation=validation)
        if args.focus and (args.data/'instances_external_val.json').exists():
            record['external_validation']=evaluate(model,Samples(args.data,'external_val'),args.workers)
        with (args.output/'epochs.jsonl').open('a')as f:f.write(json.dumps(record)+'\n')
        print(json.dumps(record),flush=True)
        state=dict(state_dict=model.state_dict(),optimizer=optimizer.state_dict(),scheduler=scheduler.state_dict(),
            scaler=scaler.state_dict(),epoch=epoch+1,classes=CLASSES,validation=validation,run=run)
        save_checkpoint(args.output/'last.pt',**state)
        if args.focus:
            # Keep immutable weights for constrained, cross-class selection.
            # Optimizer history stays only in last/best to avoid multiplying it.
            save_checkpoint(args.output/('epoch_%02d.pt'%(epoch+1)),state_dict=model.state_dict(),
                epoch=epoch+1,classes=CLASSES,validation=validation,run=run)
        if score(validation)>best:
            best=score(validation);save_checkpoint(args.output/'best.pt',**state)
        if args.focus:run.update(best_selection_score=best,selection='0.5 six-class mean AP50 + 0.5 mean cigarette/paper AP50')
        else:run.update(best_val_ap50=best)
        run.update(completed_epochs=epoch+1,elapsed_s=time.monotonic()-start)
        (args.output/'run.json').write_text(json.dumps(run,indent=2))
    run.update(status='float_training_complete',elapsed_s=time.monotonic()-start)
    (args.output/'run.json').write_text(json.dumps(run,indent=2));print(json.dumps(run),flush=True)


if __name__=='__main__':main()
