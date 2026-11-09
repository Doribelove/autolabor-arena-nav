#!/usr/bin/env python3
"""Actual mixed-six-source CUDA updates and background-gradient checks for positive CE."""
import argparse
import hashlib
import json
from pathlib import Path
import random
import time

import cv2
import numpy as np
import torch

from native_float import build_model, checkpoint_with_metadata, training_losses, supervised_loss
from positive_competition import PositiveCompetitionLoss
from train_resolution import ResolutionSamples
from train_native import ROOT, CLASSES, collate, device_batch


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--checkpoint', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    random.seed(20261108); np.random.seed(20261108); torch.manual_seed(20261108)
    torch.set_num_threads(4); cv2.setNumThreads(1)
    torch.backends.cudnn.allow_tf32 = False; torch.backends.cuda.matmul.allow_tf32 = False
    manifest = json.loads((args.data / 'manifest.json').read_bytes())
    if not manifest['training_eligible'] or (args.data / 'REVOCATION.json').exists():
        raise ValueError('Finalized train-only source required')
    for name, digest in manifest['preserved_split_sha256'].items():
        if sha(args.data / name) != digest:
            raise ValueError('Protected split changed')
    samples = ResolutionSamples(args.data, 'train', 1280, augment=True)
    choices = [next(i for i,r in enumerate(samples.rows) if any(int(b[4]) == c for b in samples.boxes[r['id']])) for c in range(6)]
    negative = next(i for i,r in enumerate(samples.rows) if not samples.boxes[r['id']])
    extra_names = {r['file_name'] for r in manifest['records']}
    extra = next(i for i,r in enumerate(samples.rows) if r['file_name'] in extra_names)
    choices += [negative, extra]
    state, metadata = checkpoint_with_metadata(args.checkpoint)
    model = build_model(ROOT / 'runtime/fcos_selftest_20261107/Heal-main').cuda().train()
    model.load_state_dict(state, strict=True)
    for module in model.modules():
        if isinstance(module, torch.nn.modules.batchnorm._BatchNorm):
            module.eval()
    criterion = PositiveCompetitionLoss(.5)
    modules = training_losses(tuple(model.head.out_strides))
    optimizer = torch.optim.AdamW(model.parameters(), lr=.000002, weight_decay=.0001)
    started, records = time.monotonic(), []
    for first in range(0, len(choices), 2):
        indices = choices[first:first + 2]
        batch = collate([samples[i] for i in indices])
        data, supervision = device_batch(batch)
        optimizer.zero_grad(set_to_none=True)
        predictions = model({'img':data['img']})
        values = criterion(predictions, data, supervision, modules, exclusive_positives=True)
        captured = criterion.last_target
        captured.logits.retain_grad()
        # The same original target/loss path is executed once by the adapter;
        # compare its untouched components to the original criterion on exactly
        # these predictions. This does not fit or relabel any heldout example.
        control = supervised_loss(predictions, data, supervision, modules, exclusive_positives=True)
        for name in control:
            torch.testing.assert_close(control[name], values[name], atol=0, rtol=0)
        expected = torch.nn.functional.cross_entropy(captured.logits[captured.positive], captured.labels[captured.positive].long()) * .5
        torch.testing.assert_close(values['positive_competition'], expected, atol=0, rtol=0)
        loss = sum(values.values())
        if not torch.isfinite(loss):
            raise ValueError('Nonfinite actual competition loss')
        loss.backward()
        points = sum(v.shape[-1] * v.shape[-2] for v in predictions[0])
        original_mask = supervision[:,None,:].expand(-1,points,-1).reshape(-1,6)
        ignored = (~captured.positive[:,None]) & (original_mask == 0)
        unknown_max = float(captured.logits.grad[ignored].abs().max()) if ignored.any() else 0.
        if unknown_max != 0:
            raise ValueError('Unknown background class gained a gradient')
        gradients = [p.grad for p in model.parameters() if p.grad is not None]
        if not gradients or not all(torch.isfinite(v).all() for v in gradients):
            raise ValueError('Missing/nonfinite actual criterion gradients')
        norm = torch.nn.utils.clip_grad_norm_(model.parameters(), 10.)
        if not torch.isfinite(norm):
            raise ValueError('Nonfinite actual optimization gradient norm')
        optimizer.step()
        row = dict(step=len(records)+1, images=[samples.rows[i]['file_name'] for i in indices],
            known_classes=[v.tolist() for v in batch['gt_classes']], original_components_exact=True,
            extra_ce_exact=True, unknown_background_gradient_max=unknown_max, finite_gradient_tensors=len(gradients),
            gradient_norm=float(norm), **criterion.last_stats)
        records.append(row); print(json.dumps(row),flush=True)
    # Explicitly empty ground-truth batch: no six-class CE is imposed on any
    # background, including the unannotated classes of partial-label sources.
    batch = collate([samples[negative],samples[negative]])
    data, supervision = device_batch(batch)
    with torch.no_grad():
        values = criterion(model({'img':data['img']}), data, supervision, modules, exclusive_positives=True)
    if criterion.last_stats['known_matched_positive_points'] != 0 or float(values['positive_competition']) != 0:
        raise ValueError('Empty annotated batch acquired a class competition target')
    sources = [Path(__file__), Path(__file__).with_name('positive_competition.py'),Path(__file__).with_name('train_resolution.py'),
        Path(__file__).with_name('train_native.py'),Path(__file__).with_name('native_float.py'),
        ROOT / 'distribution/j6m_bpu_navigation/surround/fcos_decode.py']
    source_rows = []
    for path in sources:
        relative = path.resolve().relative_to(ROOT);destination=args.output/'source'/relative
        destination.parent.mkdir(parents=True,exist_ok=True);destination.write_bytes(path.read_bytes())
        source_rows.append(dict(path=str(relative),sha256=sha(path)))
    (args.output/'source_manifest.json').write_text(json.dumps(source_rows,indent=2))
    report = dict(status='smoke_passed',steps=4,classes=CLASSES,weight=.5,input_size=1280,
        data_manifest_sha256=sha(args.data/'manifest.json'),initialization=metadata,records=records,
        negative_only_ce_exact_zero=True,source_manifest_sha256=sha(args.output/'source_manifest.json'),
        elapsed_s=time.monotonic()-started,
        scope='Four actual CUDA updates on mixed six-class train sources plus reviewed new photo; original losses identical, matched-positive CE only, unknown background gradients0. No final tests or production inference changes.')
    (args.output/'run.json').write_text(json.dumps(report,indent=2));print(json.dumps(dict(status='smoke_passed',elapsed_s=report['elapsed_s'])),flush=True)


if __name__ == '__main__':
    main()
