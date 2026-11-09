#!/usr/bin/env python3
"""Validation-only centerness ranking ablation for the two small classes.

One real float forward supplies all candidates. The production decoder is
unchanged; its frozen body is reused with only an explicit focus-score change.
"""
import argparse
import hashlib
import inspect
import json
from pathlib import Path
import time

import cv2
import numpy as np
import torch

from native_float import build_model, checkpoint_with_metadata
from train_native import Samples, metrics, nv12_tensor, ROOT
from surround import fcos_decode


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def experimental_decoder(output):
    source = inspect.getsource(fcos_decode.decode)
    anchor = '        joint = scores * center[:, None]\n'
    signature = 'min_confidence=0., nms_pre=1000, strides=STRIDES):'
    if source.count(anchor) != 1 or source.count(signature) != 1:
        raise ValueError('The recorded production decoder body changed')
    changed = source.replace(signature, 'min_confidence=0., nms_pre=1000, strides=STRIDES, centerness_power=.5):')
    changed = changed.replace(anchor, anchor +
        '        if not 0 <= centerness_power <= 1:\n'
        '            raise ValueError("Invalid centerness power")\n'
        '        if centerness_power != .5:\n'
        '            focus = np.power(scores[:, :2], 1-centerness_power) * np.power(center[:, None], centerness_power)\n'
        '            joint[:, :2] = focus * focus\n')
    destination = output / 'decode_variant.py'
    destination.write_text(changed)
    (output / 'decode_original.py').write_text(source)
    namespace = dict(np=np, STRIDES=fcos_decode.STRIDES, _top_locations=fcos_decode._top_locations,
                     sigmoid=fcos_decode.sigmoid)
    exec(compile(changed, str(destination), 'exec'), namespace)
    return namespace['decode']


@torch.no_grad()
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--checkpoint', type=Path, required=True)
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    decode = experimental_decoder(output)
    torch.set_num_threads(2)
    cv2.setNumThreads(1)
    torch.backends.cuda.matmul.allow_tf32 = False
    torch.backends.cudnn.allow_tf32 = False
    state, checkpoint = checkpoint_with_metadata(args.checkpoint)
    model = build_model(ROOT/'runtime/fcos_selftest_20261107/Heal-main', architecture=checkpoint['architecture'])
    model.load_state_dict(state, strict=True)
    model.cuda().eval()
    data = Samples(args.data, 'val')
    powers = [0., .25, .5, .75, 1.]
    predictions = {str(power): [] for power in powers}
    timings = {str(power): [] for power in powers}
    started = time.monotonic()
    for index, row in enumerate(data.rows):
        image = cv2.imread(str(args.data/row['file_name']))
        if image is None or image.shape[:2] != (row['height'], row['width']):
            raise ValueError('Source image geometry differs')
        h, w = image.shape[:2]
        scale = min(896 / w, 896 / h)
        rw, rh = round(w*scale), round(h*scale)
        padded = np.zeros((896,896,3),np.uint8)
        padded[:rh,:rw] = cv2.resize(image,(rw,rh),interpolation=cv2.INTER_LINEAR)
        raw = [value[0].cpu().numpy() for group in model({'img':nv12_tensor(padded).unsqueeze(0).cuda()}) for value in group]
        original = fcos_decode.decode(raw, min_confidence=.05, strides=tuple(model.head.out_strides))
        for power in powers:
            begin = time.monotonic()
            detections = decode(raw, min_confidence=.05, strides=tuple(model.head.out_strides), centerness_power=power)
            timings[str(power)].append((time.monotonic()-begin)*1000)
            if power == .5 and detections != original:
                raise ValueError('Default experimental decoder differs from production')
            for detection in detections:
                box = np.array(detection['bbox_model_px'])
                box[[0,2]] = np.clip(box[[0,2]],0,rw)/(rw/w)
                box[[1,3]] = np.clip(box[[1,3]],0,rh)/(rh/h)
                detection['bbox_original'] = box.tolist()
            predictions[str(power)].append(detections)
        if index % 20 == 0:
            print('Score fusion %d/%d'%(index+1,len(data)),flush=True)
    results = {name:metrics(data,values) for name,values in predictions.items()}
    for name, values in predictions.items():
        (output/('predictions_'+name+'.json')).write_text(json.dumps(values))
    report = dict(checkpoint=checkpoint, images=len(data), data_manifest_sha256=sha(args.data/'manifest.json'),
        annotation_sha256=sha(args.data/'instances_val.json'), production_decoder_sha256=sha(fcos_decode.__file__),
        experimental_decoder_sha256=sha(output/'decode_variant.py'), script_sha256=sha(__file__),
        results=results, original_default_exact=True, elapsed_s=time.monotonic()-started,
        host_decode_ms={name:dict(median=float(np.median(values)),p95=float(np.percentile(values,95))) for name,values in timings.items()},
        parameters=dict(focus_classes=[0,1], focus_score='cls**(1-power) * centerness**power', other_score='sqrt(cls*centerness)',
            centerness_powers=powers, original_power=.5, sigmoid_class_gate=.05, returned_confidence=.05,
            nms_iou=.6, nms_pre=1000, maximum=100),
        scope='Fixed validation only, no label/IoU/weights/splits changes. Focus score and corresponding location ranking change together. Nonfocus score formula unchanged, but global output capacity can interact. Host times are not J6M latency. No production changes or final-test evaluation.')
    (output/'comparison.json').write_text(json.dumps(report,indent=2))
    print(json.dumps({name:{c:value['ap50'] for c,value in result['per_class'].items()} for name,result in results.items()}),flush=True)


if __name__ == '__main__':
    main()
