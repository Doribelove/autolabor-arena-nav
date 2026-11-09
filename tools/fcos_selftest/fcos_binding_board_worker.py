#!/usr/bin/env python3
"""Saved-image binding comparison only; no sensor/ROS/vehicle access."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np


def main():
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--mode',choices=['generic','legacy'],required=True);args=p.parse_args()
    root=args.root;job=json.loads((root/'job.json').read_text());model=Path(job['model'])
    if hashlib.sha256(model.read_bytes()).hexdigest()!=job['model_sha256']:raise ValueError('Baseline HBM changed')
    if args.mode=='generic':
        from fcos_tensor import ResidentFcosTensor
        engine=ResidentFcosTensor(root/'tensor_executor.so',model,job['model_name'],job['model_sha256'],80)
        info=dict(actual_metadata=engine.metadata,binding=engine.binding.outputs,classes=80)
    else:
        from resident_fcos import ResidentFCOS
        engine=ResidentFCOS(job['reference'],model);info=dict(classes=80,legacy_abi=True)
    saved={};times=[]
    with engine:
        blank=(root/'blank.nv12').read_bytes()
        for _ in range(3):engine.infer(blank)
        for row in job['images']:
            path=root/row['file_name']
            if hashlib.sha256(path.read_bytes()).hexdigest()!=row['sha256']:raise ValueError('Input changed')
            nv12=path.read_bytes()
            for iteration in range(3):
                values,timing=engine.infer(nv12);times.append(dict(camera=row['camera'],iteration=iteration,**timing))
            for i,value in enumerate(values):saved[row['camera']+'_'+str(i)]=value.copy()
    np.savez_compressed(root/(args.mode+'_outputs.npz'),**saved)
    (root/(args.mode+'_report.json')).write_text(json.dumps(dict(scope='Official COCO80 baseline binding comparison, not six-class accuracy',
        info=info,timing=times,model_sha256=job['model_sha256']),indent=2))


if __name__=='__main__':main()
