#!/usr/bin/env python3
"""Compare output capacity using one float forward per fixed-validation image."""
import argparse
import hashlib
import json
from pathlib import Path
import time

import cv2
import numpy as np
import torch

from native_float import build_model, checkpoint_with_metadata
from train_native import Samples, metrics, nv12_tensor, ROOT
from surround.fcos_decode import decode


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


@torch.no_grad()
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--checkpoint', type=Path, required=True)
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    torch.set_num_threads(2)
    cv2.setNumThreads(1)
    torch.backends.cuda.matmul.allow_tf32 = False
    torch.backends.cudnn.allow_tf32 = False
    state, metadata = checkpoint_with_metadata(args.checkpoint)
    model = build_model(ROOT / 'runtime/fcos_selftest_20261107/Heal-main', architecture=metadata['architecture'])
    model.load_state_dict(state, strict=True)
    model.cuda().eval()
    data = Samples(args.data, 'val')
    limits = [100, 300]
    predictions = {str(limit): [] for limit in limits}
    timings = {str(limit): [] for limit in limits}
    start = time.monotonic()
    for index, row in enumerate(data.rows):
        image = cv2.imread(str(args.data / row['file_name']))
        if image is None or image.shape[:2] != (row['height'], row['width']):
            raise ValueError('Source image geometry differs')
        h, w = image.shape[:2]
        scale = min(896 / w, 896 / h)
        rw, rh = round(w * scale), round(h * scale)
        padded = np.zeros((896, 896, 3), np.uint8)
        padded[:rh, :rw] = cv2.resize(image, (rw, rh), interpolation=cv2.INTER_LINEAR)
        outputs = model({'img': nv12_tensor(padded).unsqueeze(0).cuda()})
        raw = [v[0].cpu().numpy() for group in outputs for v in group]
        for limit in limits:
            began = time.monotonic()
            detections = decode(raw, maximum=limit, min_confidence=.05, strides=tuple(model.head.out_strides))
            timings[str(limit)].append((time.monotonic() - began) * 1000)
            for detection in detections:
                box = np.array(detection['bbox_model_px'])
                box[[0, 2]] = np.clip(box[[0, 2]], 0, rw) / (rw / w)
                box[[1, 3]] = np.clip(box[[1, 3]], 0, rh) / (rh / h)
                detection['bbox_original'] = box.tolist()
            predictions[str(limit)].append(detections)
        if predictions['100'][-1] != predictions['300'][-1][:len(predictions['100'][-1])]:
            raise AssertionError('Changing only the stop limit altered existing detections')
        if index % 20 == 0:
            print('Capacity evaluation %d/%d' % (index + 1, len(data)), flush=True)
    reports = {name: metrics(data, values) for name, values in predictions.items()}
    report = dict(checkpoint=metadata, data_manifest_sha256=sha(args.data / 'manifest.json'),
        annotations_sha256=sha(args.data / 'instances_val.json'), script_sha256=sha(__file__),
        results=reports, original_prefix_exact=True, images=len(data), elapsed_s=time.monotonic() - start,
        capped_images={name: sum(len(p) == int(name) for p in values) for name, values in predictions.items()},
        host_decode_ms={name: dict(median=float(np.median(values)), p95=float(np.percentile(values, 95))) for name, values in timings.items()},
        parameters=dict(class_sigmoid_threshold=.05, returned_confidence=.05, nms_iou=.6, nms_pre=1000, output_limits=limits),
        scope='Fixed validation only; same float tensors for each capacity, no weights/labels/score metric/IoU changes. Host CPU decode times are not J6M or BPU latency. No runtime deployment or final-test evaluation.')
    (out / 'predictions.json').write_text(json.dumps(predictions))
    (out / 'comparison.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(dict(results={name: {category: value['ap50'] for category, value in values['per_class'].items()} for name, values in reports.items()}, capped_images=report['capped_images'])), flush=True)


if __name__ == '__main__':
    main()
