#!/usr/bin/env python3
"""Fine-tune the ROI backbone/head; validate actual saved FCOS proposals."""
import argparse
import collections
import hashlib
import json
from pathlib import Path
import random
import subprocess
import sys
import time

import cv2
import numpy as np
import torch
from torch.utils.data import DataLoader, Dataset, WeightedRandomSampler

from native_refiner import build_refiner, crop_tensor

ROOT = Path(__file__).resolve().parents[2]


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


class TrainingObjects(Dataset):
    def __init__(self, manifest):
        self.data = Path(manifest['data'])
        self.rows = manifest['records']

    def __len__(self):
        return len(self.rows)

    def __getitem__(self, index):
        row = self.rows[index]
        image = cv2.imread(str(self.data / row['file_name']))
        if image is None or image.shape[:2] != (row['height'], row['width']):
            raise ValueError('Training image/dimensions changed')
        value = crop_tensor(image, row['bbox_xyxy'], context=random.uniform(1.3, 1.8),
                            offset=(random.uniform(-.1, .1), random.uniform(-.1, .1)))
        if random.random() < .5:
            value = value.flip(2)
        value = torch.rot90(value, random.randrange(4), (1, 2))
        raw = value * 128 + 128
        raw[0] = (raw[0] * random.uniform(.85, 1.15)).round().clamp(0, 255)
        raw[1:] = ((raw[1:] - 128) * random.uniform(.9, 1.1) + 128).round().clamp(0, 255)
        return ((raw - 128) / 128).contiguous(), row['target']


def save(path, value):
    temporary = path.with_suffix('.tmp')
    torch.save(value, temporary)
    temporary.replace(path)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--manifest', type=Path, required=True)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--init-checkpoint', type=Path, required=True)
    parser.add_argument('--proposals', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--epochs', type=int, default=20)
    parser.add_argument('--epoch-samples', type=int, default=1500)
    parser.add_argument('--batch-size', type=int, default=16)
    parser.add_argument('--lr', type=float, default=.0001)
    parser.add_argument('--backbone-lr', type=float, default=.000001)
    parser.add_argument('--smoke-steps', type=int, default=0)
    args = parser.parse_args()
    if min(args.epochs, args.epoch_samples, args.batch_size, args.lr, args.backbone_lr) <= 0:
        raise ValueError('Expected positive training parameters')
    random.seed(20261108)
    np.random.seed(20261108)
    torch.manual_seed(20261108)
    torch.set_num_threads(4)
    cv2.setNumThreads(1)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    manifest = json.loads(args.manifest.read_bytes())
    data = Path(manifest['data'])
    if not manifest['training_eligible'] or sha(data / 'manifest.json') != manifest['data_manifest_sha256']:
        raise ValueError('Expected finalized training data')
    for name, digest in {row['file_name']: row['sha256'] for row in manifest['records']}.items():
        if sha(data / name) != digest:
            raise ValueError('Training pixels changed')
    for name, digest in manifest['protected_split_sha256'].items():
        if sha(data / name) != digest:
            raise ValueError('A fixed evaluation file changed')
    checkpoint = torch.load(str(args.init_checkpoint), map_location='cpu')
    if not checkpoint.get('trained') or checkpoint['classes'] != ['cigarette', 'paper', 'other'] or checkpoint['training_manifest_sha256'] != sha(args.manifest):
        raise ValueError('Initialization/task data identity differs')
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    snapshots = output / 'source'
    snapshots.mkdir()
    source_hashes = {}
    for name in ['train_refiner.py', 'native_refiner.py', 'evaluate_refiner_saved.py', 'train_native.py']:
        path = Path(__file__).with_name(name)
        (snapshots / name).write_bytes(path.read_bytes())
        source_hashes[name] = sha(path)
    model = build_refiner(args.source).cuda()
    model.load_state_dict(checkpoint['state_dict'], strict=True)
    model.backbone.drop_connect_rate = 0.
    baseline_path = args.init_checkpoint.parent / 'comparison.json'
    baseline = json.loads(baseline_path.read_bytes())
    if baseline['checkpoint_sha256'] != sha(args.init_checkpoint) or baseline['proposals_sha256'] != sha(args.proposals):
        raise ValueError('Initialization validation/proposal identity differs')
    initial_validation = baseline['refined']
    objects = TrainingObjects(manifest)
    counts = collections.Counter(row['target'] for row in objects.rows)
    sampler = WeightedRandomSampler([1. / counts[row['target']] for row in objects.rows],
                                    args.epoch_samples, replacement=True)
    if args.smoke_steps:
        representatives = [next(i for i, row in enumerate(objects.rows) if row['target'] == c) for c in range(3)]
        representatives.append(next(i for i, row in enumerate(objects.rows)
            if row['provenance']['kind'] == 'original_author_non_focus_object'))
        sampler = (representatives * (args.smoke_steps * args.batch_size))[:args.smoke_steps * args.batch_size]
    loader = DataLoader(objects, batch_size=args.batch_size, sampler=sampler, num_workers=2, pin_memory=True)
    optimizer = torch.optim.AdamW([dict(params=model.backbone.parameters(), lr=args.backbone_lr),
        dict(params=model.classifier.parameters(), lr=args.lr)], weight_decay=.0001)
    scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, T_max=args.epochs, eta_min=1e-7)
    run = dict(status='running', args={key: str(value) if isinstance(value, Path) else value for key, value in vars(args).items()},
        source_sha256=source_hashes, manifest_sha256=sha(args.manifest), initialization_sha256=sha(args.init_checkpoint),
        sampling='Equal total mass per cigarette/paper/other class, known train objects only.',
        augmentation='Native context1.3..1.8, center jitter+/-.1 long-side, horizontal flip and0/90/180/270deg rotation; integer Y gain.85..1.15 and UV saturation.9..1.1.',
        normalization='Same CV4.10 I420/nearest chroma YUV as FCOS; BN running statistics frozen; DropConnect disabled; FP32 TF32 disabled. Two epochs head warmup before unfreezing backbone.',
        scope='Private ROI experiment. Classification labels do not add a seventh navigation trash class. Validation uses actual fixed detector proposals; no final test or production activation.')
    (output / 'run.json').write_text(json.dumps(run, indent=2))
    start, steps = time.monotonic(), 0
    best = sum(initial_validation['per_class'][name]['ap50'] for name in ['cigarette', 'paper']) / 2
    (output / 'baseline.json').write_text(json.dumps(baseline, indent=2))
    if not args.smoke_steps:
        save(output / 'best.pt', dict(state_dict=model.state_dict(), classes=manifest['classes'], trained=True,
            training_manifest_sha256=sha(args.manifest), epoch=0, validation=initial_validation, run=run))
    for epoch in range(1, args.epochs + 1):
        model.train()
        for module in model.modules():
            if isinstance(module, torch.nn.modules.batchnorm._BatchNorm):
                module.eval()
        losses = []
        for batch_index, (inputs, targets) in enumerate(loader):
            warmup = steps < 2 if args.smoke_steps else epoch <= 2
            for parameter in model.backbone.parameters():
                parameter.requires_grad_(not warmup)
            optimizer.zero_grad(set_to_none=True)
            gpu_inputs, gpu_targets = inputs.cuda(non_blocking=True), targets.cuda(non_blocking=True)
            logits = model(gpu_inputs)
            loss = torch.nn.functional.cross_entropy(logits, gpu_targets)
            if not torch.isfinite(loss):
                raise ValueError('Non-finite actual training loss')
            loss.backward()
            norm = torch.nn.utils.clip_grad_norm_(model.parameters(), 5.)
            if not torch.isfinite(norm):
                raise ValueError('Non-finite actual training gradients')
            optimizer.step()
            steps += 1
            losses.append(float(loss.detach()))
            paired_after = None
            if args.smoke_steps:
                with torch.no_grad():
                    paired_after = float(torch.nn.functional.cross_entropy(model(gpu_inputs), gpu_targets))
                if not np.isfinite(paired_after):
                    raise ValueError('Non-finite same-batch post-update loss')
            if batch_index % 25 == 0 or args.smoke_steps:
                print(json.dumps(dict(epoch=epoch, batch=batch_index, steps=steps, loss=losses[-1],
                    gradient_norm=float(norm), head_warmup=warmup, same_batch_after_update_loss=paired_after,
                    labels=targets.tolist(), elapsed_s=time.monotonic() - start)), flush=True)
            if args.smoke_steps and steps >= args.smoke_steps:
                run.update(status='smoke_passed', steps=steps, elapsed_s=time.monotonic() - start,
                    peak_cuda_bytes=torch.cuda.max_memory_allocated())
                (output / 'run.json').write_text(json.dumps(run, indent=2))
                return
        scheduler.step()
        saved = dict(state_dict=model.state_dict(), classes=manifest['classes'], trained=True,
            training_manifest_sha256=sha(args.manifest), epoch=epoch, run=run)
        save(output / 'last.pt', saved)
        record = dict(epoch=epoch, loss=float(np.mean(losses)), elapsed_s=time.monotonic() - start)
        if epoch == 1 or epoch % 5 == 0 or epoch == args.epochs:
            snapshot = output / ('epoch_%02d.pt' % epoch)
            save(snapshot, saved)
            evaluation = output / ('evaluation_%02d' % epoch)
            command = [sys.executable, '-u', str(ROOT / 'tools/fcos_selftest/evaluate_refiner_saved.py'),
                '--manifest', str(args.manifest), '--source', str(args.source), '--checkpoint', str(snapshot),
                '--proposals', str(args.proposals), '--mode', 'full', '--output', str(evaluation)]
            subprocess.run(command, cwd=ROOT, check=True)
            comparison = json.loads((evaluation / 'comparison.json').read_bytes())
            score = sum(comparison['refined']['per_class'][name]['ap50'] for name in ['cigarette', 'paper']) / 2
            record.update(validation=comparison['refined'], evaluation=str(evaluation), score=score)
            if score > best:
                best = score
                save(output / 'best.pt', dict(saved, validation=comparison['refined']))
        with (output / 'epochs.jsonl').open('a') as stream:
            stream.write(json.dumps(record) + '\n')
        run.update(completed_epochs=epoch, elapsed_s=time.monotonic() - start, best_focus_ap50=best)
        (output / 'run.json').write_text(json.dumps(run, indent=2))
    run.update(status='float_training_complete', elapsed_s=time.monotonic() - start)
    (output / 'run.json').write_text(json.dumps(run, indent=2))


if __name__ == '__main__':
    main()
