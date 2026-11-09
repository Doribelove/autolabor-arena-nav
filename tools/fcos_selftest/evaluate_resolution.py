#!/usr/bin/env python3
"""Fixed-weight full-view resolution comparison; no train/runtime edits."""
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


@torch.no_grad()
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--checkpoint', type=Path, required=True)
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--sizes', type=int, nargs='+', default=[1280, 1536])
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if len(set(args.sizes)) != len(args.sizes) or any(size < 256 or size % 128 or size > 2048 for size in args.sizes):
        raise ValueError('Expected unique input sizes divisible by128,256..2048')
    torch.set_num_threads(4)
    cv2.setNumThreads(1)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    state, checkpoint = checkpoint_with_metadata(args.checkpoint)
    model = build_model(ROOT / 'runtime/fcos_selftest_20261107/Heal-main', architecture=checkpoint['architecture'])
    model.load_state_dict(state, strict=True)
    model.cuda().eval()
    dataset = Samples(args.data, 'val')
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    (output / 'source.py').write_bytes(Path(__file__).read_bytes())
    comparisons = {}
    for size in args.sizes:
        directory = output / ('size_%d' % size)
        directory.mkdir()
        predictions, trace = [], []
        started = time.monotonic()
        for index, row in enumerate(dataset.rows):
            path = args.data / row['file_name']
            image = cv2.imread(str(path))
            if image is None or image.shape[:2] != (row['height'], row['width']):
                raise ValueError('Validation source geometry changed')
            height, width = image.shape[:2]
            scale = min(size / width, size / height)
            resized_width, resized_height = round(width * scale), round(height * scale)
            padded = np.zeros((size, size, 3), dtype=np.uint8)
            padded[:resized_height, :resized_width] = cv2.resize(image,
                (resized_width, resized_height), interpolation=cv2.INTER_LINEAR)
            tensor = nv12_tensor(padded)[None].cuda()
            outputs = model({'img': tensor})
            raw = [value[0].float().cpu().numpy() for group in outputs for value in group]
            detections = decode(raw, min_confidence=.05, strides=tuple(model.head.out_strides), input_size=size)
            sx, sy = resized_width / width, resized_height / height
            for detection in detections:
                box = np.array(detection['bbox_model_px'])
                box[[0, 2]] = np.clip(box[[0, 2]], 0, resized_width) / sx
                box[[1, 3]] = np.clip(box[[1, 3]], 0, resized_height) / sy
                detection['bbox_original'] = box.tolist()
            predictions.append(detections)
            trace.append(dict(file_name=row['file_name'], image_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                native_size=[width, height], model_size=size, resized_size=[resized_width, resized_height],
                tensor_sha256=hashlib.sha256(tensor.cpu().numpy().tobytes()).hexdigest(), model_calls=1))
            if index % 25 == 0:
                print(json.dumps(dict(size=size, image=index, elapsed_s=time.monotonic() - started)), flush=True)
        report = dict(checkpoint=checkpoint, images=len(dataset), full=metrics(dataset, predictions),
            annotations_sha256=hashlib.sha256((args.data / 'instances_val.json').read_bytes()).hexdigest(),
            data_manifest_sha256=hashlib.sha256((args.data / 'manifest.json').read_bytes()).hexdigest(),
            trace=trace, parameters=dict(input_size=size, top_left_aspect_resize=True, class_gate=.05,
                minimum_confidence=.05, nms=.6, maximum_detections=100),
            elapsed_s=time.monotonic() - started,
            source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
            environment=dict(opencv=cv2.__version__, numpy=np.__version__, torch=torch.__version__, tf32=False),
            scope='One full-view call per validation image, fixed weights and decoder. Higher resolution applied to all six classes. Concurrent-host float times are not J6M/BPU timings. No training, final test or production geometry change.')
        (directory / 'predictions.json').write_text(json.dumps(dict(full=predictions)))
        (directory / 'comparison.json').write_text(json.dumps(report, indent=2))
        comparisons[str(size)] = dict(per_class_ap50={name: row['ap50'] for name, row in report['full']['per_class'].items()},
                                     report=str(directory / 'comparison.json'))
        (output / 'comparison.json').write_text(json.dumps(comparisons, indent=2))
        print(json.dumps({str(size): comparisons[str(size)]}), flush=True)


if __name__ == '__main__':
    main()
