#!/usr/bin/env python3
"""Compare full-view and overlapping tiles on unchanged held-out images.

Uses the same 896x896 FCOS graph for every tile, so no BPU graph input changes
are needed. This is offline evaluation and does not publish robot observations.
"""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import time

import cv2
import numpy as np
import torch

from native_float import build_model,checkpoint_with_metadata
from train_native import Samples,metrics,nv12_tensor,overlap,ROOT
from surround.fcos_decode import decode


@torch.no_grad()
def predict(model,image):
    h,w=image.shape[:2];scale=min(896/w,896/h);rw,rh=round(w*scale),round(h*scale)
    padded=np.zeros((896,896,3),np.uint8);padded[:rh,:rw]=cv2.resize(image,(rw,rh),interpolation=cv2.INTER_LINEAR)
    outputs=model({'img':nv12_tensor(padded).unsqueeze(0).cuda()})
    detections=decode([v[0].cpu().numpy()for group in outputs for v in group],min_confidence=.05,
        strides=tuple(model.head.out_strides))
    for p in detections:
        box=np.array(p['bbox_model_px']);box[[0,2]]=np.clip(box[[0,2]],0,rw)/(rw/w);box[[1,3]]=np.clip(box[[1,3]],0,rh)/(rh/h)
        p['bbox_original']=box.tolist()
    return detections


def merge_focus(detections,threshold=.5):
    # Keep other classes' full-image detections unchanged.
    keep=[d for d in detections if d['class_id']not in (0,1)]
    for cls in (0,1):
        candidates=sorted([d for d in detections if d['class_id']==cls],key=lambda p:-p['confidence'])
        selected=[]
        while candidates and len(selected)<100:
            first=candidates.pop(0);selected.append(first)
            if candidates:
                ious=overlap(np.array(first['bbox_original']),np.array([d['bbox_original']for d in candidates]))
                candidates=[d for d,iou in zip(candidates,ious)if iou<=threshold]
        keep.extend(selected)
    return keep


def tiled_predict(model,image,full):
    h,w=image.shape[:2];tw,th=round(w*.6),round(h*.6);all_results=list(full)
    for y in (0,h-th):
        for x in (0,w-tw):
            for d in predict(model,image[y:y+th,x:x+tw]):
                if d['class_id']not in (0,1):continue
                x0,y0,x1,y1=d['bbox_original']
                # Reject boxes truncated by an interior tile border.
                if (x>0 and x0<3)or(y>0 and y0<3)or(x+tw<w and x1>tw-3)or(y+th<h and y1>th-3):continue
                d['bbox_original']=[x0+x,y0+y,x1+x,y1+y];all_results.append(d)
    return merge_focus(all_results)


def main():
    p=argparse.ArgumentParser();p.add_argument('--checkpoint',type=Path,required=True)
    p.add_argument('--data',type=Path,default=ROOT/'runtime/fcos_selftest_20261107/data/selftest6')
    p.add_argument('--source',type=Path,default=ROOT/'runtime/fcos_selftest_20261107/Heal-main')
    p.add_argument('--split',default='val');p.add_argument('--output',type=Path,required=True)
    p.add_argument('--tiles',action='store_true');args=p.parse_args()
    torch.set_num_threads(2);cv2.setNumThreads(1)
    state,checkpoint_info=checkpoint_with_metadata(args.checkpoint)
    model=build_model(args.source,architecture=checkpoint_info['architecture']);model.load_state_dict(state,strict=True);model.cuda().eval()
    data=Samples(args.data,args.split);plain=[];tiled=[];start=time.monotonic()
    for i,row in enumerate(data.rows):
        image=cv2.imread(str(args.data/row['file_name']));predictions=predict(model,image);plain.append(predictions)
        if args.tiles:tiled.append(tiled_predict(model,image,predictions))
        if i%20==0:print('evaluated',i+1,'/',len(data),flush=True)
    report=dict(checkpoint=str(args.checkpoint),checkpoint_info=checkpoint_info,split=args.split,images=len(data),elapsed_s=time.monotonic()-start,
        annotations_sha256=hashlib.sha256((args.data/('instances_'+args.split+'.json')).read_bytes()).hexdigest(),
        data_manifest_sha256=hashlib.sha256((args.data/'manifest.json').read_bytes()).hexdigest(),
        full=metrics(data,plain),scope='Unchanged held-out images. Public-data detection, not vehicle localization.')
    if args.tiles:report['tiled']=metrics(data,tiled)
    report['by_source']={}
    for source in sorted({r['source']for r in data.rows}):
        indices=[i for i,r in enumerate(data.rows)if r['source']==source]
        subset=copy.copy(data);subset.rows=[data.rows[i]for i in indices]
        item=dict(images=len(indices),full=metrics(subset,[plain[i]for i in indices]))
        if args.tiles:item['tiled']=metrics(subset,[tiled[i]for i in indices])
        report['by_source'][source]=item
    args.output.parent.mkdir(parents=True,exist_ok=True);args.output.write_text(json.dumps(report,indent=2))
    args.output.with_suffix('.predictions.json').write_text(json.dumps(dict(full=plain,tiled=tiled)))
    print(json.dumps(report),flush=True)


if __name__=='__main__':main()
