#!/usr/bin/env python3
"""Compare the saved prior decoder and new default on actual CUDA outputs."""
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path

import cv2
import numpy as np
import torch

from native_float import build_model, checkpoint_state
from train_native import Samples, nv12_tensor
from surround.fcos_decode import decode


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--previous', type=Path, required=True)
    parser.add_argument('--checkpoint', type=Path, required=True)
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    spec = importlib.util.spec_from_file_location('previous_fcos_decoder', args.previous)
    previous = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(previous)
    torch.set_num_threads(4)
    cv2.setNumThreads(1)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    dataset = Samples(args.data, 'val')
    rows = [next(row for row in dataset.rows if row['source'] == 'taco' and
        any(box[4] == category for box in dataset.boxes[row['id']])) for category in [0, 1]]
    rows.extend(next(row for row in dataset.rows if row['source'] == source) for source in ['foda', 'penn'])
    model = build_model(args.source).cuda().eval()
    model.load_state_dict(checkpoint_state(args.checkpoint), strict=True)
    records = []
    with torch.no_grad():
        for row in rows:
            path = args.data / row['file_name']
            image = cv2.imread(str(path))
            height, width = image.shape[:2]
            scale = min(896 / width, 896 / height)
            w, h = round(width * scale), round(height * scale)
            padded = np.zeros((896, 896, 3), np.uint8)
            padded[:h, :w] = cv2.resize(image, (w, h), interpolation=cv2.INTER_LINEAR)
            outputs = model({'img': nv12_tensor(padded)[None].cuda()})
            raw = [value[0].cpu().numpy() for group in outputs for value in group]
            checks = []
            for kwargs in [{}, dict(min_confidence=.05), dict(class_ids=[0, 1, 4], min_confidence=.4)]:
                before = previous.decode(raw, **kwargs)
                after = decode(raw, **kwargs)
                explicit = decode(raw, input_size=896, **kwargs)
                if before != after or before != explicit:
                    raise ValueError('Default896 actual detections changed')
                checks.append(dict(kwargs=kwargs, detections=len(after), exact_equal=True))
            records.append(dict(file_name=row['file_name'], image_sha256=hashlib.sha256(path.read_bytes()).hexdigest(), checks=checks))
    report = dict(passed=True, actual_images=4, decode_comparisons=12, records=records,
        previous_sha256=hashlib.sha256(args.previous.read_bytes()).hexdigest(),
        current_sha256=hashlib.sha256((Path(__file__).resolve().parents[2] / 'distribution/j6m_bpu_navigation/surround/fcos_decode.py').read_bytes()).hexdigest(),
        scope='Same actual CUDA896 outputs through saved old/new default/explicit896 decoder; classes, boxes, scores and order exactly equal. No navigation, BPU model change or final-test inference.')
    if args.output.exists():
        raise FileExistsError(args.output)
    args.output.write_text(json.dumps(report, indent=2))
    print(json.dumps(dict(passed=True, actual_images=4, decode_comparisons=12)))


if __name__ == '__main__':
    main()
