#!/usr/bin/env python3
"""Measure native-scale focus tiles on large validation images only.

Image dimensions alone decide dispatch. Other classes keep full-view results.
This is an offline float experiment, not a deployed BPU tile scheduler.
"""
import argparse
import hashlib
import json
from pathlib import Path
import time

import cv2
import torch

from evaluate_focus import predict, merge_focus
from native_float import build_model, checkpoint_with_metadata
from train_native import Samples, metrics, ROOT


def starts(length, size, overlap):
    if length <= size:
        return [0]
    step = round(size * (1-overlap))
    positions = list(range(0,length-size+1,step))
    if positions[-1] != length-size:
        positions.append(length-size)
    return positions


@torch.no_grad()
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--checkpoint', type=Path, required=True)
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--tile-size', type=int, default=896)
    parser.add_argument('--overlap', type=float, default=.2)
    parser.add_argument('--minimum-full-scale', type=float, default=.75)
    args = parser.parse_args()
    if not 0 <= args.overlap < .9 or not 0 < args.minimum_full_scale <= 1 or args.tile_size < 64:
        raise ValueError('Invalid geometry recipe')
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    (output/'source.py').write_bytes(Path(__file__).read_bytes())
    torch.set_num_threads(2)
    cv2.setNumThreads(1)
    torch.backends.cuda.matmul.allow_tf32 = False
    torch.backends.cudnn.allow_tf32 = False
    state, checkpoint = checkpoint_with_metadata(args.checkpoint)
    model = build_model(ROOT/'runtime/fcos_selftest_20261107/Heal-main', architecture=checkpoint['architecture'])
    model.load_state_dict(state,strict=True)
    model.cuda().eval()
    data = Samples(args.data,'val')
    full, tiled, trace = [], [], []
    started = time.monotonic()
    for index, row in enumerate(data.rows):
        path = args.data/row['file_name']
        image = cv2.imread(str(path))
        if image is None or image.shape[:2] != (row['height'],row['width']):
            raise ValueError('Source geometry changed')
        begin = time.monotonic()
        h,w = image.shape[:2]
        original = predict(model,image)
        full.append(original)
        all_results = list(original)
        rectangles = []
        if min(896/w,896/h) < args.minimum_full_scale:
            for y in starts(h,args.tile_size,args.overlap):
                for x in starts(w,args.tile_size,args.overlap):
                    X,Y = min(w,x+args.tile_size),min(h,y+args.tile_size)
                    rectangles.append([x,y,X,Y])
                    for detection in predict(model,image[y:Y,x:X]):
                        if detection['class_id'] not in (0,1):
                            continue
                        x0,y0,x1,y1 = detection['bbox_original']
                        if ((x>0 and x0<3) or (y>0 and y0<3) or
                                (X<w and x1>X-x-3) or (Y<h and y1>Y-y-3)):
                            continue
                        detection['bbox_original'] = [x+x0,y+y0,x+x1,y+y1]
                        all_results.append(detection)
        combined = merge_focus(all_results) if rectangles else list(original)
        if [d for d in combined if d['class_id']not in (0,1)] != [d for d in original if d['class_id']not in (0,1)]:
            raise ValueError('Nonfocus detections changed')
        tiled.append(combined)
        trace.append(dict(file_name=row['file_name'], image_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
            native_size=[w,h],tiles=rectangles,model_calls=1+len(rectangles),wall_s=time.monotonic()-begin))
        if index%10==0:
            print('Native tiles %d/%d; calls %d'%(index+1,len(data),len(rectangles)+1),flush=True)
    report = dict(checkpoint=checkpoint,images=len(data),full=metrics(data,full),tiled=metrics(data,tiled),
        annotations_sha256=hashlib.sha256((args.data/'instances_val.json').read_bytes()).hexdigest(),
        data_manifest_sha256=hashlib.sha256((args.data/'manifest.json').read_bytes()).hexdigest(),
        parameters=dict(tile_size=args.tile_size,overlap=args.overlap,minimum_full_scale=args.minimum_full_scale,
            focus_classes=[0,1],class_gate=.05,min_confidence=.05,within_view_nms=.6,merge_focus_nms=.5,maximum_focus_per_class=100),
        trace=trace,elapsed_s=time.monotonic()-started,opencv=cv2.__version__,nonfocus_full_results_exact=True,
        scope='Fixed public validation only. Native-scale focus tiles dispatched solely from image dimensions. Other four classes retain the full-view detections. CPU/GPU times include concurrent training load and are not J6M/BPU/capture-to-map latency. No production change or final-test access.')
    (output/'comparison.json').write_text(json.dumps(report,indent=2))
    (output/'predictions.json').write_text(json.dumps(dict(full=full,tiled=tiled)))
    print(json.dumps({name:{c:v['ap50']for c,v in report[name]['per_class'].items()}for name in ['full','tiled']}),flush=True)


if __name__ == '__main__':
    main()
