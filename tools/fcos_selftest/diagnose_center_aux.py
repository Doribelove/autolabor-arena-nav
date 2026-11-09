#!/usr/bin/env python3
"""Separate center-confidence, grid-cell geometry and actual decoded coverage."""
import argparse
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np
import torch

from native_center_aux import CenterAuxHead, decode_auxiliary
from train_native import overlap


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


@torch.no_grad()
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--cache', type=Path, required=True)
    parser.add_argument('--checkpoint', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    torch.set_num_threads(4)
    cv2.setNumThreads(1)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    manifest = json.loads((args.cache / 'manifest.json').read_bytes())
    if manifest['status'] != 'complete' or not manifest['validation_inputs_and_original_detections_exact']:
        raise ValueError('Complete actual fixed-validation cache required')
    saved = torch.load(str(args.checkpoint), map_location='cpu')
    if saved['model_kind'] != 'fcos_small_center_aux_v1' or not saved['fit_completed'] or saved['cache_manifest_sha256'] != sha(args.cache / 'manifest.json'):
        raise ValueError('Expected an immutable actual trained auxiliary snapshot')
    head = CenterAuxHead().cuda().eval()
    head.load_state_dict(saved['state_dict'], strict=True)
    records = []
    rows = [json.loads(line) for line in (args.cache / 'index.jsonl').read_text().splitlines()]
    for row in rows:
        if row['split'] != 'val':
            continue
        values = np.load(args.cache / row['feature_file'])
        outputs = [value.cpu() for value in head(torch.from_numpy(values['low'])[None].cuda(), torch.from_numpy(values['high'])[None].cuda())]
        predictions = decode_auxiliary(outputs, row['scale'], row['valid_size'], row['original_size'])
        heat = outputs[0].sigmoid()[0].numpy()
        offset, size = outputs[1][0].numpy(), outputs[2][0].numpy()
        sx, sy = row['scale']
        for box, category in zip(row['boxes_model'], row['classes']):
            box = np.asarray(box)
            if category not in [0, 1] or max(box[2:] - box[:2]) > 160:
                continue
            cx, cy = (box[:2] + box[2:]) / 2
            ix, iy = int(cx // 4), int(cy // 4)
            first = category * 2
            dx, dy = offset[first:first + 2, iy, ix]
            width, height = np.exp(np.clip(size[first:first + 2, iy, ix], -8, 8)) * 4
            predicted_cx, predicted_cy = (ix + .5 + dx) * 4, (iy + .5 + dy) * 4
            oracle_box = np.array([predicted_cx - width / 2, predicted_cy - height / 2,
                predicted_cx + width / 2, predicted_cy + height / 2])
            cell_iou = float(overlap(box, oracle_box[None])[0])
            native = box / np.array([sx, sy, sx, sy])
            candidates = [p for p in predictions if p['class_id'] == category]
            candidate_iou = overlap(native, np.array([p['bbox_original'] for p in candidates]).reshape(-1, 4))
            records.append(dict(file_name=row['file_name'], category=category, bbox_model=box.tolist(),
                model_short_side=float(min(box[2:] - box[:2])), gt_cell_probability=float(heat[category, iy, ix]),
                local3x3_max_probability=float(heat[category, max(0, iy - 1):iy + 2, max(0, ix - 1):ix + 2].max()),
                gt_cell_oracle_box_iou=cell_iou, actual_decoded_best_iou=float(max(candidate_iou, default=0.))))
    summary = {}
    for category, name in [(0, 'cigarette'), (1, 'paper')]:
        values = [row for row in records if row['category'] == category]
        summary[name] = dict(objects=len(values),
            gt_cell_probability_quantiles=np.percentile([row['gt_cell_probability'] for row in values], [10, 50, 90]).tolist(),
            gt_cell_oracle_iou_quantiles=np.percentile([row['gt_cell_oracle_box_iou'] for row in values], [10, 50, 90]).tolist(),
            gt_cell_oracle_iou50=sum(row['gt_cell_oracle_box_iou'] >= .5 for row in values),
            actual_decoded_iou30=sum(row['actual_decoded_best_iou'] >= .3 for row in values),
            actual_decoded_iou50=sum(row['actual_decoded_best_iou'] >= .5 for row in values))
    result = dict(summary=summary, records=records, checkpoint_sha256=sha(args.checkpoint),
        cache_manifest_sha256=sha(args.cache / 'manifest.json'), epoch=saved['epoch'], source_sha256=sha(__file__),
        scope='Fixed-val diagnosis on small GT <=160modelpixels. GT cell lookup is oracle diagnosis only; actual decoded coverage uses unmodified model outputs and no GT candidate filtering. Not a test/detection AP or vehicle result.')
    if args.output.exists():
        raise FileExistsError(args.output)
    args.output.write_text(json.dumps(result, indent=2))
    print(json.dumps(summary), flush=True)


if __name__ == '__main__':
    main()
