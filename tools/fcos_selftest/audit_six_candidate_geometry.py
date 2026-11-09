#!/usr/bin/env python3
"""Locate geometric candidate loss before class gates, top-K and initial NMS."""
import argparse
import collections
import hashlib
import json
from pathlib import Path
import time

import cv2
import numpy as np
import torch

from native_center_aux import CenterAuxHead, decode_auxiliary
from native_float import build_model, checkpoint_with_metadata
from train_native import ROOT, overlap
from train_resolution import ResolutionSamples
from surround.fcos_decode import decode, sigmoid, _top_locations

WORK = ROOT / 'runtime/fcos_goal_20261108'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def map_boxes(boxes, scale, valid):
    values = np.asarray(boxes, dtype=float).reshape(-1, 4).copy()
    values[:, [0, 2]] = np.clip(values[:, [0, 2]], 0, valid[0]) / scale[0]
    values[:, [1, 3]] = np.clip(values[:, [1, 3]], 0, valid[1]) / scale[1]
    return values


def raw_geometry(outputs, strides):
    boxes, gated, top = [], [], []
    for level, stride in enumerate(strides):
        classes, height, width = outputs[level].shape
        score = sigmoid(outputs[level]).reshape(classes, -1).T
        center = sigmoid(outputs[10 + level]).reshape(-1)
        ranking = (score * center[:, None]).max(1)
        chosen = _top_locations(ranking, 1000)
        gate = (score.max(1) > .05) & (np.sqrt(ranking) >= .05)
        keep = np.zeros(len(ranking), dtype=bool)
        keep[chosen] = True
        distance = np.maximum(outputs[5 + level].reshape(4, -1).T, 0) * stride
        points = np.arange(len(ranking))
        x, y = (points % width + .5) * stride, (points // width + .5) * stride
        boxes.append(np.column_stack([x - distance[:, 0], y - distance[:, 1], x + distance[:, 2], y + distance[:, 3]]))
        gated.append(gate)
        top.append(gate & keep)
    return np.concatenate(boxes), np.concatenate(gated), np.concatenate(top)


@torch.no_grad()
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    torch.set_num_threads(4)
    cv2.setNumThreads(1)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    dataset = ResolutionSamples(args.data, 'val', 1280)
    state, metadata = checkpoint_with_metadata(WORK / 'train_v4_legacy_crops/best.pt')
    model = build_model(ROOT / 'runtime/fcos_selftest_20261107/Heal-main').cuda().eval()
    model.load_state_dict(state, strict=True)
    auxiliary = CenterAuxHead().cuda().eval()
    auxiliary_checkpoint = WORK / 'train_center_aux_giou/epoch_05.pt'
    auxiliary.load_state_dict(torch.load(str(auxiliary_checkpoint), map_location='cpu')['state_dict'], strict=True)
    original_cache = [json.loads(line) for line in (WORK / 'center_aux_feature_cache/index.jsonl').read_text().splitlines()]
    reference = {row['file_name']: row for row in original_cache if row['split'] == 'val'}
    union_cache = {row['file_name']: row['proposals'] for row in [json.loads(line) for line in
        (WORK / 'six_validation_cache/index.jsonl').read_text().splitlines()]}
    doc = json.loads((args.data / 'instances_val.json').read_bytes())
    annotations = collections.defaultdict(list)
    for a in doc['annotations']:
        x, y, w, h = a['bbox']
        annotations[a['image_id']].append((a['category_id'] - 1, np.array([x, y, x + w, y + h])))
    args.output.mkdir(parents=True, exist_ok=False)
    counts = {name: collections.Counter() for name in ['cigarette', 'paper']}
    records, trace, expanded_predictions = [], [], []
    started = time.monotonic()
    for i, row in enumerate(dataset.rows):
        item = dataset[i]
        tensor = item['img'][None].cuda()
        input_sha = hashlib.sha256(tensor.cpu().numpy().tobytes()).hexdigest()
        if input_sha != reference[row['file_name']]['input_tensor_sha256']:
            raise ValueError('Actual frozen detector input differs from reference')
        features = model.backbone(tensor)
        pyramid = model.neck(features)
        groups = model.head(pyramid)
        raw = [value[0].float().cpu().numpy() for group in groups for value in group]
        aux = [value.cpu() for value in auxiliary(features[1], pyramid[0])]
        raw_path = args.output / ('raw_%04d.npz' % i)
        np.savez_compressed(raw_path, **{'fcos_%02d' % j: value for j, value in enumerate(raw)},
            **{'aux_%02d' % j: value.numpy() for j, value in enumerate(aux)})
        scale, valid = item['scale'], item['size']
        standard = decode(raw, min_confidence=.05, strides=tuple(model.head.out_strides), input_size=1280)
        expanded = decode(raw, min_confidence=.05, nms_iou=.8, maximum=300,
            strides=tuple(model.head.out_strides), input_size=1280)
        for values in [standard, expanded]:
            for p in values:
                p['bbox_original'] = map_boxes([p['bbox_model_px']], scale, valid)[0].tolist()
        expected = reference[row['file_name']]['original_predictions']
        for p in standard:
            # Source reference dictionaries contain no extra data-dependent
            # transform; keep the exact decoder output convention.
            p.pop('detection_source', None)
        if standard != expected:
            raise ValueError('Default detector predictions differ from actual frozen reference')
        additions = decode_auxiliary(aux, scale, valid, [row['width'], row['height']])
        all_boxes, gated, top = raw_geometry(raw, tuple(model.head.out_strides))
        all_boxes = map_boxes(all_boxes, scale, valid)
        stage = dict(all_regression_geometry=all_boxes, any_class_score_gate=all_boxes[gated],
            level_top1000=all_boxes[top], production_nms06_cap100=np.array([p['bbox_original'] for p in standard]).reshape(-1, 4),
            expanded_nms08_cap300=np.array([p['bbox_original'] for p in expanded]).reshape(-1, 4),
            current_plus_aux=np.array([p['bbox_original'] for p in union_cache[row['file_name']]]).reshape(-1, 4),
            expanded_plus_aux=np.array([p['bbox_original'] for p in expanded + additions]).reshape(-1, 4))
        for category, gt in annotations[row['id']]:
            if category not in [0, 1]:
                continue
            name = ['cigarette', 'paper'][category]
            counts[name]['objects'] += 1
            value = dict(file_name=row['file_name'], category=category, bbox_original=gt.tolist(), stages={})
            for key, boxes in stage.items():
                maximum = float(max(overlap(gt, boxes), default=0.))
                value['stages'][key] = maximum
                counts[name][key] += int(maximum >= .5)
            records.append(value)
        expanded_predictions.append(expanded + additions)
        trace.append(dict(file_name=row['file_name'], input_sha256=input_sha,
            raw_file=raw_path.name, raw_sha256=sha(raw_path), default_reference_exact=True))
        if i % 20 == 0:
            print(json.dumps(dict(image=i, counts=counts, elapsed_s=time.monotonic() - started)), flush=True)
    (args.output / 'expanded_predictions.json').write_text(json.dumps(expanded_predictions))
    result = dict(status='complete', counts=counts, records=records, trace=trace,
        base_checkpoint=metadata, auxiliary_checkpoint_sha256=sha(auxiliary_checkpoint),
        annotations_sha256=sha(args.data / 'instances_val.json'), source_sha256=sha(__file__),
        elapsed_s=time.monotonic() - started,
        scope='Actual CUDA raw detector/center outputs. GT is used only for stage-wise geometry diagnosis, not online filtering. All-regression geometry ignores scores and is oracle coverage, not AP/recall or a deployed method. Explicit .8/300 proposal experiment is offline; original .6/100 decoder/runtime defaults unchanged. Final tests not read/scored.')
    (args.output / 'diagnosis.json').write_text(json.dumps(result, indent=2))
    (args.output / 'source.py').write_bytes(Path(__file__).read_bytes())
    print(json.dumps(dict(status='complete', counts=counts, elapsed_s=result['elapsed_s'])), flush=True)


if __name__ == '__main__':
    main()
