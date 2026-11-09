#!/usr/bin/env python3
"""Compare production NumPy decoder to actual HEAL methods, with CPU Torch."""
import argparse
import ast
import json
from pathlib import Path
import sys
import typing

import numpy as np
import torch
from torchvision.ops import batched_nms

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'distribution/j6m_bpu_navigation'))
from surround.fcos_decode import decode, SIZES


def reference(source):
    scope = dict(vars(typing), torch=torch, Tensor=torch.Tensor,
                 batched_nms=batched_nms, PostProcessorBase=torch.nn.Module)
    for name, symbols in [('target.py', ('get_points', 'distance2bbox')),
                          ('decoder.py', ('FCOSDecoder', 'multiclass_nms'))]:
        path = source/'heal/models/task_modules/fcos'/name
        tree = ast.parse(path.read_text())
        nodes = [n for n in tree.body if isinstance(n, (ast.ClassDef, ast.FunctionDef)) and n.name in symbols]
        for n in nodes:
            n.decorator_list = []
        exec(compile(ast.Module(body=nodes, type_ignores=[]), str(path), 'exec'), scope)
    return scope['FCOSDecoder']


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--source', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--sizes', type=int, nargs='+', default=[896])
    args = p.parse_args()
    torch.set_num_threads(2)
    decoder_class = reference(args.source)
    records = []
    cases=[(5,17,(8,16,32,64,128)),(5,29,(8,16,32,64,128)),
            (80,41,(8,16,32,64,128)),(80,71,(8,16,32,64,128)),
            (6,81,(4,8,16,32,64)),(6,91,(4,8,16,32,64))]
    for input_size,classes,seed,strides in [(size,*case)for size in args.sizes for case in cases]:
        rng = np.random.RandomState(seed)
        sizes=tuple(input_size//s for s in strides)
        raw = [rng.normal(-6, 1.5, (classes,s,s)).astype('float32') for s in sizes]
        raw += [rng.normal(3, 2, (4,s,s)).astype('float32') for s in sizes]
        raw += [rng.normal(-1, 1.7, (1,s,s)).astype('float32') for s in sizes]
        ref = decoder_class(num_classes=classes, strides=list(strides),
            bbox_relu=True, upscale_bbox_pred=True, nms_sqrt=True,
            test_cfg=dict(score_thr=.05,nms_pre=1000,nms=dict(name='nms',iou_threshold=.6),max_per_img=100))
        tensors = [torch.from_numpy(v).unsqueeze(0) for v in raw]
        expected = ref((tensors[:5],tensors[5:10],tensors[10:]),
                       dict(layout=['chw'],pad_shape=[(3,input_size,input_size)]))['pred_bboxes'][0].numpy()
        actual = np.array([[*d['bbox_model_px'],d['confidence'],d['class_id']] for d in decode(raw,strides=strides,input_size=input_size)])
        np.testing.assert_allclose(actual,expected,rtol=1e-6,atol=1e-4)
        records.append(dict(input_size=input_size,classes=classes,seed=seed,strides=strides,detections=len(actual),
                            max_abs_difference=float(np.max(np.abs(actual-expected))),passed=True))
    # One low-centerness true candidate: old product scoring drops it at 0.4,
    # HEAL sqrt confidence retains it. Also exercise negative-distance ReLU.
    raw = [np.full((80,s,s),-20.,'float32') for s in SIZES]
    raw += [np.ones((4,s,s),'float32') for s in SIZES]
    raw += [np.full((1,s,s),-20.,'float32') for s in SIZES]
    raw[0][39,10,20] = 2.
    raw[10][0,10,20] = -1.
    raw[5][0,10,20] = -2.
    box = decode(raw,class_ids=[39],min_confidence=.4)
    assert len(box)==1 and box[0]['class_id']==39 and box[0]['bbox_model_px'][0]==164.
    assert decode(raw,class_ids=[0],min_confidence=.4)==[]
    raw[0][0,0,0]=np.nan
    try: decode(raw)
    except ValueError: pass
    else: raise AssertionError('nonfinite input accepted')
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(dict(reference=str(args.source),cases=records,
        negative_distance_and_task_filter_passed=True,nonfinite_rejected=True),indent=2))
    print(json.dumps(records))


if __name__=='__main__': main()
