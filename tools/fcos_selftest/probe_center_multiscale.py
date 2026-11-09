#!/usr/bin/env python3
"""Exercise real paired-resolution feature batches and CUDA head updates."""
import argparse
import hashlib
import json
from pathlib import Path

import cv2
import torch

from center_aux_geometry import CenterGIoULoss
from center_aux_multiscale import make_loader
from native_center_aux import CenterAuxHead, auxiliary_loss


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--cache', type=Path, required=True)
    parser.add_argument('--cache-small', type=Path, required=True)
    parser.add_argument('--initialization-control', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    torch.manual_seed(20261108)
    torch.set_num_threads(4)
    cv2.setNumThreads(1)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    records = [json.loads(line) for line in (args.cache / 'index.jsonl').read_text().splitlines()]
    train = [row for row in records if row['split'] == 'train']
    loader, metadata = make_loader(args.cache, train, args.cache_small, 8, 2, 0)
    head = CenterAuxHead().cuda().train()
    initial = torch.load(str(args.initialization_control), map_location='cpu')
    if initial['epoch'] != 0 or initial['cache_manifest_sha256'] != sha(args.cache / 'manifest.json'):
        raise ValueError('Expected paired baseline initial head')
    for name, value in head.state_dict().items():
        if not torch.equal(value.cpu(), initial['state_dict'][name]):
            raise ValueError('Paired initial head differs: ' + name)
    geometry = CenterGIoULoss(weight=2.)
    optimizer = torch.optim.AdamW(head.parameters(), lr=.001, weight_decay=.0001)
    trace = []
    for step, batch in enumerate(loader):
        low, high = batch['low'].cuda().float(), batch['high'].cuda().float()
        target = {name: batch[name].cuda() for name in ['heatmap', 'known', 'offset', 'log_size', 'regression']}
        optimizer.zero_grad(set_to_none=True)
        output = head(low, high)
        values = auxiliary_loss(output, target)
        values['box_giou'] = geometry(output, target)
        loss = sum(values.values())
        if not torch.isfinite(loss):
            raise ValueError('Nonfinite paired-resolution loss')
        loss.backward()
        gradients = [value.grad for value in head.parameters() if value.grad is not None]
        if len(gradients) != 18 or not all(torch.isfinite(value).all() for value in gradients):
            raise ValueError('Missing or nonfinite paired-resolution gradient')
        norm = torch.nn.utils.clip_grad_norm_(head.parameters(), 10.)
        if not torch.isfinite(norm):
            raise ValueError('Nonfinite gradient norm')
        optimizer.step()
        trace.append(dict(step=step, input_size=int(low.shape[-1]) * 4,
            low_shape=list(low.shape), high_shape=list(high.shape),
            output_shapes=[list(value.shape) for value in output],
            train_indices=batch['index'].tolist(), positive_cells=int(target['regression'].sum()),
            losses={name: float(value.detach()) for name, value in values.items()},
            finite_gradient_tensors=len(gradients)))
    if [row['input_size'] for row in trace] != [1280, 640, 1280, 640]:
        raise ValueError('Expected four homogeneous alternating scale batches')
    sources = [Path(__file__), Path(__file__).with_name('center_aux_multiscale.py'),
        Path(__file__).with_name('native_center_aux.py'), Path(__file__).with_name('center_aux_geometry.py')]
    report = dict(passed=True, steps=4, paired_initialization_exact=True,
        cache_manifest_sha256=sha(args.cache / 'manifest.json'),
        small_cache_manifest_sha256=sha(args.cache_small / 'manifest.json'),
        source_sha256={str(path.resolve()): sha(path) for path in sources},
        scale_augmentation=metadata, trace=trace,
        scope='Four real training-only CUDA updates with alternating actual640/1280 image features. No validation/test inference, BPU deployment or vehicle control.')
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output / 'probe.json').write_text(json.dumps(report, indent=2))
    for path in sources:
        (args.output / path.name).write_bytes(path.read_bytes())
    print(json.dumps(dict(passed=True, steps=4, scales=[row['input_size'] for row in trace],
        finite_gradient_tensors=[row['finite_gradient_tensors'] for row in trace])), flush=True)


if __name__ == '__main__':
    main()
