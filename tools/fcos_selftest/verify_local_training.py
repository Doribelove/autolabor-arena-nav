#!/usr/bin/env python3
"""Exercise newly reviewed labels through the actual CUDA FCOS target/loss."""
import argparse
import hashlib
import json
from pathlib import Path
import random

import numpy as np
import torch

from native_float import build_model, checkpoint_state, supervised_loss, training_losses
from train_native import Samples, collate, device_batch


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--checkpoint', type=Path, required=True)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    random.seed(20261108)
    np.random.seed(20261108)
    torch.manual_seed(20261108)
    torch.set_num_threads(4)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    samples = Samples(args.data, 'train', augment=True)
    selected = []
    for category in [0, 1]:
        selected.extend([i for i, row in enumerate(samples.rows)
            if row['source'] == 'local_task_review' and row['supervised_classes'] == [category]][:2])
    if len(selected) != 4:
        raise ValueError('Need two new reviewed parents in each focus class')
    model = build_model(args.source)
    model.load_state_dict(checkpoint_state(args.checkpoint))
    model.cuda().train()
    for module in model.modules():
        if isinstance(module, torch.nn.modules.batchnorm._BatchNorm):
            module.eval()
    modules = training_losses()
    records = []
    for first in [0, 2]:
        batch = collate([samples[i] for i in selected[first:first + 2]])
        data, supervision = device_batch(batch)
        model.zero_grad(set_to_none=True)
        values = supervised_loss(model({'img': data['img']}), data, supervision, modules,
                                 exclusive_positives=True, known_center_negative_fraction=.5)
        loss = sum(values.values())
        if not torch.isfinite(loss):
            raise ValueError('Non-finite actual loss')
        loss.backward()
        gradients = [value.grad for value in model.parameters() if value.grad is not None]
        if not gradients or not all(torch.isfinite(value).all() for value in gradients):
            raise ValueError('Missing or non-finite actual gradients')
        records.append(dict(indices=selected[first:first + 2],
            images=[samples.rows[i]['file_name'] for i in selected[first:first + 2]],
            labels=[value.tolist() for value in batch['gt_classes']],
            supervision=batch['supervision'].tolist(),
            loss_components={key: float(value.detach()) for key, value in values.items()},
            finite_gradient_tensors=len(gradients)))
    report = dict(passed=True, batches=records,
        data_manifest_sha256=hashlib.sha256((args.data / 'manifest.json').read_bytes()).hexdigest(),
        checkpoint_sha256=hashlib.sha256(args.checkpoint.read_bytes()).hexdigest(),
        source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        scope='New local-derived cigarette and paper samples, real augmentation/target/loss/CUDA backward. No optimizer update, model export, validation score, or independent label verification.')
    if args.output.exists():
        raise FileExistsError(args.output)
    args.output.write_text(json.dumps(report, indent=2))
    print(json.dumps(report))


if __name__ == '__main__':
    main()
