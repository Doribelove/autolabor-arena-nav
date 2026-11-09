#!/usr/bin/env python3
"""Check real new negative inputs and zero loss gradients for unknown classes."""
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
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--checkpoint', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    random.seed(20261108)
    np.random.seed(20261108)
    torch.manual_seed(20261108)
    torch.set_num_threads(4)
    samples = Samples(args.data, 'train', augment=True)
    negative = [i for i, row in enumerate(samples.rows) if row['source'] == 'taco_natural_negative'][:2]
    positive = next(i for i, row in enumerate(samples.rows) if any(box[4] == 0 for box in samples.boxes[row['id']]))
    if len(negative) != 2:
        raise ValueError('Need two actual new negative parents')
    model = build_model(args.source).cuda().train()
    model.load_state_dict(checkpoint_state(args.checkpoint), strict=True)
    for module in model.modules():
        if isinstance(module, torch.nn.modules.batchnorm._BatchNorm):
            module.eval()
    modules = training_losses()
    records = []
    for indices in [negative, [negative[0], positive]]:
        batch = collate([samples[index] for index in indices])
        data, supervision = device_batch(batch)
        model.zero_grad(set_to_none=True)
        predictions = model({'img': data['img']})
        for value in predictions[0]:
            value.retain_grad()
        values = supervised_loss(predictions, data, supervision, modules,
            exclusive_positives=True, known_center_negative_fraction=.5)
        loss = sum(values.values())
        if not torch.isfinite(loss):
            raise ValueError('Non-finite actual negative/mixed loss')
        loss.backward()
        gradients = [parameter.grad for parameter in model.parameters() if parameter.grad is not None]
        if not gradients or not all(torch.isfinite(value).all() for value in gradients):
            raise ValueError('Non-finite actual parameter gradients')
        record = dict(indices=indices, images=[samples.rows[i]['file_name'] for i in indices],
            supervision=batch['supervision'].tolist(), positive_boxes=[len(boxes) for boxes in batch['gt_bboxes']],
            losses={name: float(value.detach()) for name, value in values.items()},
            finite_parameter_gradient_tensors=len(gradients))
        if indices == negative:
            if any(len(boxes) for boxes in batch['gt_bboxes']) or batch['supervision'].tolist() != [[1., 1., 0., 0., 1., 0.]] * 2:
                raise ValueError('New scene target absence/unknown supervision differs')
            unknown = max(float(value.grad[:, [2, 3, 5]].abs().max()) for value in predictions[0])
            known = sum(float(value.grad[:, [0, 1, 4]].abs().sum()) for value in predictions[0])
            if unknown != 0. or known <= 0 or record['losses']['reg'] != 0. or record['losses']['centerness'] != 0.:
                raise ValueError('Unknown classes were supervised or blank scene produced target geometry loss')
            record.update(unknown_class_logit_gradient_max=unknown, known_class_logit_gradient_abs_sum=known)
        records.append(record)
    report = dict(passed=True, batches=records,
        data_manifest_sha256=hashlib.sha256((args.data / 'manifest.json').read_bytes()).hexdigest(),
        checkpoint_sha256=hashlib.sha256(args.checkpoint.read_bytes()).hexdigest(),
        source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        scope='Actual augmented CUDA FCOS target/loss/backward. New negatives supervise only cigarette/paper/bottle; leaf/stone/person output loss gradients exactly zero for negative-only batch. No optimizer, independent label truth or new detection accuracy established.')
    if args.output.exists():
        raise FileExistsError(args.output)
    args.output.write_text(json.dumps(report, indent=2))
    print(json.dumps(report))


if __name__ == '__main__':
    main()
