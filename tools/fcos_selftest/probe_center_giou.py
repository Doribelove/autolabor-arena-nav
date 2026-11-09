#!/usr/bin/env python3
"""Actual cached-image CUDA updates with official HEAL box-overlap loss."""
import argparse
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np
import torch

from center_aux_geometry import CenterGIoULoss
from native_center_aux import CenterAuxHead, auxiliary_loss, make_targets, target_batch


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--cache', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    torch.manual_seed(20261108)
    torch.set_num_threads(4)
    cv2.setNumThreads(1)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    manifest = json.loads((args.cache / 'manifest.json').read_bytes())
    if manifest['status'] != 'complete':
        raise ValueError('Actual feature cache required')
    records = [json.loads(line) for line in (args.cache / 'index.jsonl').read_text().splitlines()]
    train = [row for row in records if row['split'] == 'train']
    selected = [next(row for row in train if row['small_positive_counts'][0] and row['subgrid_positive_centers']),
                next(row for row in train if row['small_positive_counts'][1])]
    low, high, targets = [], [], []
    for row in selected:
        saved = np.load(args.cache / row['feature_file'])
        low.append(torch.from_numpy(saved['low']))
        high.append(torch.from_numpy(saved['high']))
        targets.append(make_targets(row['boxes_model'], row['classes'], row['supervised'], 1280, valid_size=row['valid_size']))
    low, high = torch.stack(low).cuda().float(), torch.stack(high).cuda().float()
    target = target_batch(targets, 'cuda')
    head = CenterAuxHead().cuda().train()
    geometry = CenterGIoULoss(weight=2.)
    optimizer = torch.optim.AdamW(head.parameters(), lr=.001, weight_decay=.0001)
    trace = []
    for step in range(4):
        optimizer.zero_grad(set_to_none=True)
        outputs = head(low, high)
        values = auxiliary_loss(outputs, target)
        values['box_giou'] = geometry(outputs, target)
        predicted, actual = geometry.boxes(outputs, target)
        indices = torch.nonzero(target['regression'])
        origin = torch.stack([indices[:, 3].float() + .5, indices[:, 2].float() + .5], dim=1).repeat(1, 2)
        relative = geometry.loss._cal_giou_loss(predicted, actual)
        absolute = geometry.loss._cal_giou_loss((predicted + origin) * 4, (actual + origin) * 4)
        torch.testing.assert_close(relative, absolute, atol=5e-4, rtol=5e-4)
        loss = sum(values.values())
        if not torch.isfinite(loss):
            raise ValueError('Nonfinite actual GIoU training loss')
        loss.backward()
        gradients = [parameter.grad for parameter in head.parameters() if parameter.grad is not None]
        if not gradients or not all(torch.isfinite(value).all() for value in gradients):
            raise ValueError('Missing/nonfinite actual GIoU gradients')
        norm = torch.nn.utils.clip_grad_norm_(head.parameters(), 10.)
        if not torch.isfinite(norm):
            raise ValueError('Nonfinite gradient norm')
        optimizer.step()
        trace.append(dict(step=step, losses={name: float(value.detach()) for name, value in values.items()},
            finite_gradient_tensors=len(gradients), gradient_norm=float(norm),
            cell_vs_actual_pixel_giou_max_abs=float((relative - absolute).abs().max())))
    args.output.mkdir(parents=True, exist_ok=False)
    sources = [Path(__file__), Path(__file__).with_name('center_aux_geometry.py')]
    report = dict(passed=True, steps=4, source_files=[row['file_name'] for row in selected],
        actual_subgrid_centers=[row['tiny_centers'] for row in targets], trace=trace,
        cache_manifest_sha256=sha(args.cache / 'manifest.json'),
        source_sha256={str(path.resolve()): sha(path) for path in sources},
        criterion='Actual supplied HEAL GIoULoss weight2 on predicted center/size boxes; same heatmap/offset/logsize losses retained.',
        scope='Four actual private CUDA updates and cell-relative vs original-pixel overlap check. No validation/test scoring or deployment.')
    (args.output / 'probe.json').write_text(json.dumps(report, indent=2))
    for path in sources:
        (args.output / path.name).write_bytes(path.read_bytes())
    print(json.dumps(report), flush=True)


if __name__ == '__main__':
    main()
