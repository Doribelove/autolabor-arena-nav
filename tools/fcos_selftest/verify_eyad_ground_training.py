#!/usr/bin/env python3
"""Exercise author-labeled ground-photo1280 training and unknown-class masks."""
import argparse
import hashlib
import json
from pathlib import Path
import random
import time

import cv2
import numpy as np
import torch

from native_float import build_model, checkpoint_with_metadata, supervised_loss, training_losses
from train_native import collate, device_batch, ROOT
from train_resolution import ResolutionSamples


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--checkpoint', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    random.seed(20261108)
    np.random.seed(20261108)
    torch.manual_seed(20261108)
    torch.set_num_threads(4)
    cv2.setNumThreads(1)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    manifest = json.loads((args.data / 'manifest.json').read_bytes())
    if not manifest['training_eligible'] or manifest['only_new_supervised_class'] != 0 or (args.data / 'REVOCATION.json').exists():
        raise ValueError('Expected finalized source-author cigarette labels after task screening')
    samples = ResolutionSamples(args.data, 'train', 1280, augment=True)
    selected = [i for i, row in enumerate(samples.rows) if row['source'] == 'eyad_ground' and row['supervised_classes'] == [0]][:8]
    if len(selected) != 8:
        raise ValueError('Eight new reviewed photos required for four actual updates')
    args.output.mkdir(parents=True, exist_ok=False)
    state, initialization = checkpoint_with_metadata(args.checkpoint)
    model = build_model(ROOT / 'runtime/fcos_selftest_20261107/Heal-main')
    model.load_state_dict(state, strict=True)
    model.cuda().train()
    for module in model.modules():
        if isinstance(module, torch.nn.modules.batchnorm._BatchNorm):
            module.eval()
    modules = training_losses(tuple(model.head.out_strides))
    optimizer = torch.optim.AdamW([dict(params=model.backbone.parameters(), lr=.000002),
        dict(params=model.neck.parameters(), lr=.00001), dict(params=model.head.parameters(), lr=.00002)], weight_decay=.0001)
    started, records = time.monotonic(), []
    for first in range(0, 8, 2):
        indices = selected[first:first + 2]
        batch = collate([samples[i] for i in indices])
        if any(value.numel() == 0 or not (value == 0).all() for value in batch['gt_classes']):
            raise ValueError('New-source cigarette labels disappeared or changed class during augmentation')
        data, supervision = device_batch(batch)
        optimizer.zero_grad(set_to_none=True)
        predictions = model({'img': data['img']})
        for logits in predictions[0]:
            logits.retain_grad()
        targets = modules[0](data, predictions)[0]
        values = supervised_loss(predictions, data, supervision, modules, exclusive_positives=True)
        loss = sum(values.values())
        if not torch.isfinite(loss):
            raise ValueError('Nonfinite actual CUDA training loss')
        loss.backward()
        gradients = [parameter.grad for parameter in model.parameters() if parameter.grad is not None]
        if not gradients or not all(torch.isfinite(value).all() for value in gradients):
            raise ValueError('Missing or nonfinite actual gradients')
        # Unknown classes stay ignored on background. A known positive object
        # retains existing exclusive-positive competing-class supervision.
        positive = (targets['target'] >= 0) & (targets['target'] < 6) & (targets['weight'] > 0)
        classifier_grad = torch.cat([value.grad.permute(0, 2, 3, 1).reshape(len(indices), -1, 6)
            for value in predictions[0]], dim=1).reshape(-1, 6)
        background_max = float(classifier_grad[~positive, 1:].abs().max())
        if background_max != 0.:
            raise ValueError('Unknown background class gained supervision')
        norm = torch.nn.utils.clip_grad_norm_(model.parameters(), 10.)
        if not torch.isfinite(norm):
            raise ValueError('Nonfinite actual gradient norm')
        optimizer.step()
        records.append(dict(step=len(records) + 1, images=[samples.rows[i]['file_name'] for i in indices],
            labels=[value.tolist() for value in batch['gt_classes']], supervision=batch['supervision'].tolist(),
            loss_components={key: float(value.detach()) for key, value in values.items()},
            finite_gradient_tensors=len(gradients), gradient_norm=float(norm),
            unknown_background_class_gradient_max=background_max))
        print(json.dumps(records[-1]), flush=True)
    sources = [Path(__file__), Path(__file__).with_name('train_resolution.py'), Path(__file__).with_name('train_native.py'),
        Path(__file__).with_name('native_float.py'), ROOT / 'distribution/j6m_bpu_navigation/surround/fcos_decode.py']
    source_records = []
    for path in sources:
        relative = path.resolve().relative_to(ROOT)
        dest = args.output / 'source' / relative
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.write_bytes(path.read_bytes())
        source_records.append(dict(path=str(relative), sha256=sha(path)))
    (args.output / 'source_manifest.json').write_text(json.dumps(source_records, indent=2))
    report = dict(status='smoke_passed', steps=4, input_size=1280, actual_new_source_photos=8,
        data_manifest_sha256=sha(args.data / 'manifest.json'), initialization=initialization, records=records,
        source_manifest_sha256=sha(args.output / 'source_manifest.json'), elapsed_s=time.monotonic() - started,
        peak_cuda_bytes=torch.cuda.max_memory_allocated(),
        scope='Four actual private CUDA updates through unmodified1280 trainer components on new cigarette photos. No held-out scoring or production activation.')
    (args.output / 'run.json').write_text(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
