#!/usr/bin/env python3
"""Real CUDA forward/backward check for enriched-data COCO initialization."""
import argparse
import hashlib
import json
from pathlib import Path
import random

import cv2
import numpy as np
import torch

from native_float import build_model, load_pretrained, training_losses, supervised_loss
from train_native import Samples, collate, device_batch, ROOT


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--data',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    if args.output.exists():
        raise ValueError('Preserve the previous smoke result')
    torch.set_num_threads(2)
    cv2.setNumThreads(1)
    random.seed(20261107)
    np.random.seed(20261107)
    torch.manual_seed(20261107)
    pretrained=ROOT/'runtime/fcos_selftest_20261107/pretrained/float-checkpoint-best.pth.tar'
    model=build_model(ROOT/'runtime/fcos_selftest_20261107/Heal-main')
    transfer=load_pretrained(model,pretrained)
    model.cuda().train()
    for module in model.modules():
        if isinstance(module,torch.nn.modules.batchnorm._BatchNorm):module.eval()
    data=Samples(args.data,'train')
    indices=[]
    for category in range(6):
        chosen=next(i for i,row in enumerate(data.rows)if any(int(box[4])==category and min(box[2]-box[0],box[3]-box[1])*min(896/row['width'],896/row['height'])>10 for box in data.boxes[row['id']]))
        indices.append(chosen)
    negative=next(i for i,row in enumerate(data.rows)if not data.boxes[row['id']])
    indices.extend([negative,indices[0]])
    modules=training_losses()
    records=[]
    for offset in range(0,len(indices),2):
        rows=[data[i]for i in indices[offset:offset+2]]
        batch=collate(rows)
        inputs,supervision=device_batch(batch)
        model.zero_grad(set_to_none=True)
        predictions=model({'img':inputs['img']})
        losses=supervised_loss(predictions,inputs,supervision,modules,exclusive_positives=True)
        total=sum(losses.values())
        if not torch.isfinite(total):raise ValueError('Nonfinite fresh loss')
        total.backward()
        grads=[parameter.grad for parameter in model.parameters()if parameter.grad is not None]
        if not grads or not all(torch.isfinite(value).all()for value in grads):raise ValueError('Nonfinite fresh gradient')
        records.append(dict(images=[data.rows[i]['file_name']for i in indices[offset:offset+2]],
            classes=[sorted(set(int(box[4])for box in data.boxes[data.rows[i]['id']]))for i in indices[offset:offset+2]],
            losses={key:float(value.detach())for key,value in losses.items()},gradient_tensors=len(grads)))
    report=dict(passed=True,data_manifest_sha256=hashlib.sha256((args.data/'manifest.json').read_bytes()).hexdigest(),
        pretrained_sha256=hashlib.sha256(pretrained.read_bytes()).hexdigest(),transfer=transfer,batches=records,
        source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        scope='Actual CUDA six-class positives plus reviewed negative, original HEAL COCO initialization and partial-label loss. No optimizer, checkpoint changes, validation/test scoring, BPU inference or vehicle control.')
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(report,indent=2))
    print(json.dumps(dict(passed=True,batches=len(records),data_manifest_sha256=report['data_manifest_sha256'])),flush=True)


if __name__=='__main__':
    main()
