#!/usr/bin/env python3
"""Observe the actual legacy crop function without changing labels/tensors."""
import argparse
import collections
import hashlib
import inspect
import json
from pathlib import Path
import random
import textwrap

import cv2
import numpy as np
import torch
from torch.utils.data import WeightedRandomSampler

import train_native
from prepare_dpx import CLASSES


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--data',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--samples',type=int,default=1200)
    args=parser.parse_args()
    output=args.output.resolve()
    output.mkdir(parents=True,exist_ok=False)
    torch.set_num_threads(2)
    cv2.setNumThreads(1)
    random.seed(20261108)
    np.random.seed(20261108)
    torch.manual_seed(20261108)
    data=train_native.Samples(args.data,'train',augment=True,focus=False)
    events=[]

    def observe(row,before,after,crop):
        for old,new in zip(before,after):
            width,height=new[2]-new[0],new[3]-new[1]
            if width<2 or height<2:continue
            fraction=float(width*height/((old[2]-old[0])*(old[3]-old[1])))
            events.append(dict(file_name=row['file_name'],class_id=int(old[4]),visible_fraction=fraction,
                original_box=old.tolist(),clipped_box=new.tolist(),crop=crop))

    source=textwrap.dedent(inspect.getsource(train_native.Samples.__getitem__))
    first='raw[:,[0,2]]=np.clip(raw[:,[0,2]]-x0,0,x1-x0)'
    second='raw[:,[1,3]]=np.clip(raw[:,[1,3]]-y0,0,y1-y0)'
    lines=source.splitlines(keepends=True)
    if sum(line.strip()==first for line in lines)!=1 or sum(line.strip()==second for line in lines)!=1:
        raise ValueError('Actual crop function changed; review instrumentation')
    instrumented_lines=[]
    for line in lines:
        indent=line[:len(line)-len(line.lstrip())]
        if line.strip()==first:instrumented_lines.append(indent+'original_crop_boxes=raw.copy()\n')
        instrumented_lines.append(line)
        if line.strip()==second:instrumented_lines.append(indent+'observe(row,original_crop_boxes,raw,[x0,y0,x1,y1])\n')
    changed=''.join(instrumented_lines)
    (output/'original_getitem.py').write_text(source)
    (output/'instrumented_getitem.py').write_text(changed)
    namespace=dict(train_native.__dict__,observe=observe)
    exec(compile(changed,str(output/'instrumented_getitem.py'),'exec'),namespace)
    instrumented=namespace['__getitem__']
    # Verify that the observation hook does not alter augmentation RNG or data.
    for index in range(6):
        before=random.getstate()
        a=instrumented(data,index)
        after=random.getstate()
        random.setstate(before)
        b=data[index]
        for key in ['img','boxes','labels','supervised']:
            if not torch.equal(a[key],b[key]):raise ValueError('Observation changed actual sample '+key)
        if after!=random.getstate():raise ValueError('Observation changed RNG consumption')
        random.setstate(after)
    events.clear()
    presence=[set(int(box[4])for box in data.boxes[row['id']])for row in data.rows]
    counts=collections.Counter(c for labels in presence for c in labels)
    negatives=sum(not labels for labels in presence)
    priorities=[3,3,1,1,1,1]
    weights=[sum(priorities[c]/counts[c]for c in labels)if labels else 1/max(1,negatives)for labels in presence]
    draws=list(WeightedRandomSampler(weights,args.samples,replacement=True))
    for index in draws:
        instrumented(data,index)
    summary={}
    for category,name in enumerate(CLASSES):
        rows=[r for r in events if r['class_id']==category]
        summary[name]=dict(retained_crop_instances=len(rows),under_30_percent_visible=sum(r['visible_fraction']<.3 for r in rows),
            under_50_percent_visible=sum(r['visible_fraction']<.5 for r in rows),
            median_visible_fraction=float(np.median([r['visible_fraction']for r in rows]))if rows else None)
    report=dict(samples=args.samples,seed=20261108,summary=summary,events=events,
        data_manifest_sha256=hashlib.sha256((args.data/'manifest.json').read_bytes()).hexdigest(),
        source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        original_function_sha256=hashlib.sha256(source.encode()).hexdigest(),sample_and_rng_checks_exact=True,
        scope='Training-only weighted sampling audit with the actual legacy40% crop code. Counts are retained GT instances observed in crop events, not all training instances or validation recall. No label/augmentation/optimizer/runtime changes, final-test access or BPU inference.')
    (output/'audit.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(summary),flush=True)


if __name__=='__main__':
    main()
