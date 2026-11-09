#!/usr/bin/env python3
"""Train only a small center head on actual cached frozen-FCOS features."""
import argparse
import copy
import hashlib
import json
import os
from pathlib import Path
import time

import cv2
import numpy as np
import torch
from torch.utils.data import DataLoader, Dataset, WeightedRandomSampler

from native_center_aux import CenterAuxHead, make_targets, auxiliary_loss, decode_auxiliary
from train_native import Samples, metrics, overlap


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


class CachedRegions(Dataset):
    def __init__(self, root, records):
        self.root, self.records = root, records

    def __len__(self):
        return len(self.records)

    def __getitem__(self, index):
        row = self.records[index]
        saved = np.load(self.root / row['feature_file'])
        target = make_targets(row['boxes_model'], row['classes'], row['supervised'], 1280, valid_size=row['valid_size'])
        return dict(low=torch.from_numpy(saved['low']), high=torch.from_numpy(saved['high']), index=index,
            **{name: target[name] for name in ['heatmap', 'known', 'offset', 'log_size', 'regression']})


def merge_focus(original, additions, scale, specialist):
    """Preserve every nonfocus detection; merge focus boxes with per-class NMS."""
    result = copy.deepcopy([row for row in original if row['class_id'] not in [0, 1]])
    sx, sy = scale
    for category in [0, 1]:
        existing = []
        for row in original:
            if row['class_id'] != category:
                continue
            x, y, right, bottom = row['bbox_original']
            if not specialist or max((right - x) * sx, (bottom - y) * sy) > 160.:
                existing.append(copy.deepcopy(row))
        pending = existing + copy.deepcopy([row for row in additions if row['class_id'] == category])
        pending.sort(key=lambda row: -row['confidence'])
        count = 0
        while pending and count < 100:
            chosen = pending.pop(0)
            result.append(chosen)
            count += 1
            if pending:
                ious = overlap(np.asarray(chosen['bbox_original']), np.asarray([row['bbox_original'] for row in pending]))
                pending = [row for row, iou in zip(pending, ious) if iou <= .6]
    if [row for row in original if row['class_id'] not in [0, 1]] != [row for row in result if row['class_id'] not in [0, 1]]:
        raise ValueError('Original nonfocus detections changed')
    return result


@torch.no_grad()
def evaluate(head, cache, records, dataset):
    head.eval()
    predictions = {'union': [], 'small_specialist': []}
    for row in records:
        saved = np.load(cache / row['feature_file'])
        low = torch.from_numpy(saved['low'])[None].cuda().float()
        high = torch.from_numpy(saved['high'])[None].cuda().float()
        # Numeric decoder only runs on CPU. All learned head layers use CUDA
        # in this floating development run; the final target remains BPU.
        outputs = [value.cpu() for value in head(low, high)]
        additions = decode_auxiliary(outputs, row['scale'], row['valid_size'], row['original_size'])
        for name in predictions:
            predictions[name].append(merge_focus(row['original_predictions'], additions, row['scale'], name == 'small_specialist'))
    return {name: metrics(dataset, values) for name, values in predictions.items()}, predictions


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--cache', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--epochs', type=int, default=12)
    parser.add_argument('--epoch-samples', type=int, default=1200)
    parser.add_argument('--batch-size', type=int, default=2)
    parser.add_argument('--lr', type=float, default=.001)
    parser.add_argument('--workers', type=int, default=2)
    parser.add_argument('--box-giou-weight', type=float, default=0.)
    parser.add_argument('--giou-probe', type=Path)
    parser.add_argument('--initialization-control', type=Path)
    parser.add_argument('--cache-small', type=Path, help='Optional actual640 training-image scale; validation stays1280')
    args = parser.parse_args()
    torch.manual_seed(20261108)
    torch.set_num_threads(4)
    cv2.setNumThreads(1)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    cache = args.cache.resolve()
    manifest = json.loads((cache / 'manifest.json').read_bytes())
    contract = json.loads((cache / 'contract.json').read_bytes())
    if (manifest['status'] != 'complete' or manifest['contract_sha256'] != sha(cache / 'contract.json')
            or manifest['index_sha256'] != sha(cache / 'index.jsonl')
            or not manifest['validation_inputs_and_original_detections_exact']):
        raise ValueError('Complete actual frozen feature cache and fixed-val control required')
    source = Path(__file__).with_name('native_center_aux.py').resolve()
    if sha(source) != contract['source_sha256'][str(source)]:
        raise ValueError('Auxiliary head/target code differs from actual cache probe')
    data = Path(contract['data'])
    if sha(data / 'manifest.json') != contract['data_manifest_sha256']:
        raise ValueError('Training source data changed')
    for name, digest in contract['protected_split_sha256'].items():
        if sha(data / name) != digest:
            raise ValueError('Protected evaluation identity changed')
    entries = [json.loads(line) for line in (cache / 'index.jsonl').read_text().splitlines()]
    # Validate each source cache file once, before optimizer admission. No live
    # source tree or production input is modified by feature training.
    for row in entries:
        if sha(cache / row['feature_file']) != row['feature_sha256']:
            raise ValueError('Frozen feature artifact changed')
    train = [row for row in entries if row['split'] == 'train']
    validation = [row for row in entries if row['split'] == 'val']
    if len(train) != manifest['train_images'] or len(validation) != manifest['validation_images']:
        raise ValueError('Incomplete cache split index')
    validation_dataset = Samples(data, 'val')
    if [row['file_name'] for row in validation] != [row['file_name'] for row in validation_dataset.rows]:
        raise ValueError('Fixed validation cache order differs')
    args.output.mkdir(parents=True, exist_ok=False)
    for path in [Path(__file__), source]:
        (args.output / path.name).write_bytes(path.read_bytes())
    base_path = Path(manifest['checkpoint']['path'])
    if sha(base_path) != contract['checkpoint_sha256']:
        raise ValueError('Frozen base model changed')
    os.link(base_path, args.output / 'frozen_fcos_base.pt')
    presence = [np.asarray(row['small_positive_counts']) > 0 for row in train]
    counts = np.asarray(presence).sum(0)
    negative_count = sum(not value.any() for value in presence)
    weights = [sum(3. / max(1, counts[category]) for category in [0, 1] if value[category])
        if value.any() else 1. / max(1, negative_count) for value in presence]
    sampler = WeightedRandomSampler(weights, args.epoch_samples, replacement=True)
    loader = DataLoader(CachedRegions(cache, train), batch_size=args.batch_size, sampler=sampler,
        num_workers=args.workers, pin_memory=True)
    scale_augmentation = None
    scale_source = None
    if args.cache_small:
        from center_aux_multiscale import make_loader
        loader, scale_augmentation = make_loader(cache, train, args.cache_small.resolve(),
            args.epoch_samples, args.batch_size, args.workers)
        scale_source = Path(__file__).with_name('center_aux_multiscale.py')
        (args.output / scale_source.name).write_bytes(scale_source.read_bytes())
    head = CenterAuxHead().cuda()
    initialization_control = None
    if args.initialization_control:
        control = torch.load(str(args.initialization_control), map_location='cpu')
        if control['epoch'] != 0 or control['cache_manifest_sha256'] != sha(cache / 'manifest.json'):
            raise ValueError('Expected the untrained initial head from the paired baseline')
        for name, value in head.state_dict().items():
            if not torch.equal(value.cpu(), control['state_dict'][name]):
                raise ValueError('Paired initial head differs: ' + name)
        initialization_control = dict(path=str(args.initialization_control.resolve()),
            sha256=sha(args.initialization_control), all_tensors_exact=True)
    geometry = None
    geometry_source = None
    if args.box_giou_weight < 0:
        raise ValueError('Nonnegative geometry loss weight required')
    if args.box_giou_weight:
        if not args.giou_probe:
            raise ValueError('Actual CUDA geometry criterion probe required')
        proof = json.loads((args.giou_probe / 'probe.json').read_bytes())
        if not proof['passed'] or proof['steps'] != 4 or proof['cache_manifest_sha256'] != sha(cache / 'manifest.json'):
            raise ValueError('Geometry probe/cache differs')
        for name, digest in proof['source_sha256'].items():
            if sha(name) != digest:
                raise ValueError('Actual geometry probe source changed')
        # Preserve the baseline's sampler RNG across importing optional HEAL
        # criterion dependencies. The head already has its paired initialization.
        cpu_rng, cuda_rng = torch.get_rng_state(), torch.cuda.get_rng_state()
        from center_aux_geometry import CenterGIoULoss
        geometry = CenterGIoULoss(weight=args.box_giou_weight)
        torch.set_rng_state(cpu_rng)
        torch.cuda.set_rng_state(cuda_rng)
        geometry_source = Path(__file__).with_name('center_aux_geometry.py')
        (args.output / geometry_source.name).write_bytes(geometry_source.read_bytes())
    optimizer = torch.optim.AdamW(head.parameters(), lr=args.lr, weight_decay=.0001)
    scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, T_max=args.epochs, eta_min=args.lr * .01)
    baseline = metrics(validation_dataset, [row['original_predictions'] for row in validation])
    (args.output / 'baseline.json').write_text(json.dumps(baseline, indent=2))
    baseline_focus = {name: baseline['per_class'][name]['ap50'] for name in ['cigarette', 'paper']}
    best = (min(baseline_focus.values()), sum(baseline_focus.values()) / 2)
    run = dict(status='running', args={name: str(value) if isinstance(value, Path) else value for name, value in vars(args).items()},
        cache_manifest_sha256=sha(cache / 'manifest.json'), cache_contract_sha256=sha(cache / 'contract.json'),
        data_manifest_sha256=contract['data_manifest_sha256'], base_checkpoint=manifest['checkpoint'],
        source_sha256={str(path): sha(path) for path in [Path(__file__), source]},
        box_giou_weight=args.box_giou_weight, initialization_control=initialization_control,
        geometry_source_sha256=None if geometry_source is None else sha(geometry_source),
        scale_augmentation=scale_augmentation,
        scale_source_sha256=None if scale_source is None else sha(scale_source),
        trainable_parameters=sum(value.numel() for value in head.parameters()),
        original_fcos_parameters_in_optimizer=0, small_training_positive_photos=counts.tolist(),
        sampler='3:3:1 total mass cigarette/paper/negative images, using only training small-target presence.',
        geometry='stride4 nearest centers, class-specific offsets/log sizes, <=160pixel target side. Original full-range FCOS remains frozen.',
        feature_precision='Frozen training features FP16 storage, CUDA head FP32; validation real frozen full FP32 features.',
        selection='Both focus AP50 must be >= original FCOS; maximize minimum focusAP50, then mean, on fixed validation only.',
        completed_epochs=0, best_epoch=0, best_mode='original_fcos', best_focus_ap50=baseline_focus,
        scope='New10570parameter auxiliary head only; no original model optimizer or existing training queue reorder. Fixed val only, final tests sealed. No production, BPU accuracy claim or vehicle operation.')
    started, steps = time.monotonic(), 0
    def save_run():
        (args.output / 'run.json').write_text(json.dumps(run, indent=2))
    def save_checkpoint(path, epoch, mode, result):
        torch.save(dict(state_dict={key: value.detach().cpu().clone() for key, value in head.state_dict().items()},
            model_kind='fcos_small_center_aux_v1', fit_completed=epoch > 0, epoch=epoch, routing_mode=mode,
            base_checkpoint=manifest['checkpoint'], cache_manifest_sha256=run['cache_manifest_sha256'],
            training_data_sha256=contract['data_manifest_sha256'], validation=result, run=copy.deepcopy(run)), path)
    save_run()
    save_checkpoint(args.output / 'best.pt', 0, 'original_fcos', baseline)
    for epoch in range(args.epochs):
        head.train()
        total, batches, epoch_started = {}, 0, time.monotonic()
        for batch_index, batch in enumerate(loader):
            low, high = batch['low'].cuda(non_blocking=True).float(), batch['high'].cuda(non_blocking=True).float()
            targets = {name: batch[name].cuda(non_blocking=True) for name in ['heatmap', 'known', 'offset', 'log_size', 'regression']}
            optimizer.zero_grad(set_to_none=True)
            outputs = head(low, high)
            values = auxiliary_loss(outputs, targets)
            if geometry is not None:
                # Same actual prediction tensors and targets as classification,
                # center offset and log size; this adds direct box overlap loss.
                values['box_giou'] = geometry(outputs, targets)
            loss = sum(values.values())
            if not torch.isfinite(loss):
                raise ValueError('Nonfinite actual auxiliary training loss')
            loss.backward()
            norm = torch.nn.utils.clip_grad_norm_(head.parameters(), 10.)
            if not torch.isfinite(norm):
                raise ValueError('Nonfinite actual auxiliary gradient')
            optimizer.step()
            batches += 1
            steps += 1
            for name, value in values.items():
                total[name] = total.get(name, 0.) + float(value.detach())
            if batch_index % 40 == 0:
                print(json.dumps(dict(epoch=epoch + 1, batch=batch_index, steps=steps,
                    losses={name: float(value.detach()) for name, value in values.items()},
                    gradient_norm=float(norm), elapsed_s=time.monotonic() - started)), flush=True)
        scheduler.step()
        results, predictions = evaluate(head, cache, validation, validation_dataset)
        record = dict(epoch=epoch + 1, epoch_seconds=time.monotonic() - epoch_started,
            loss={name: value / batches for name, value in total.items()}, validation=results)
        with (args.output / 'epochs.jsonl').open('a') as file:
            file.write(json.dumps(record) + '\n')
        for mode, result in results.items():
            focus = {name: result['per_class'][name]['ap50'] for name in ['cigarette', 'paper']}
            score = (min(focus.values()), sum(focus.values()) / 2)
            if all(focus[name] >= baseline_focus[name] for name in focus) and score > best:
                best = score
                run.update(best_epoch=epoch + 1, best_mode=mode, best_focus_ap50=focus)
                save_checkpoint(args.output / 'best.pt', epoch + 1, mode, result)
                (args.output / 'best_predictions.json').write_text(json.dumps(predictions[mode]))
                (args.output / 'best_validation.json').write_text(json.dumps(result, indent=2))
        save_checkpoint(args.output / ('epoch_%02d.pt' % (epoch + 1)), epoch + 1, 'both_modes', results)
        run.update(completed_epochs=epoch + 1, elapsed_s=time.monotonic() - started)
        save_run()
        print(json.dumps(dict(epoch=epoch + 1, focus_ap50={mode: {name: result['per_class'][name]['ap50'] for name in ['cigarette', 'paper']} for mode, result in results.items()},
            best_epoch=run['best_epoch'], best_mode=run['best_mode'], elapsed_s=run['elapsed_s'])), flush=True)
    run.update(status='float_training_complete', elapsed_s=time.monotonic() - started)
    save_run()


if __name__ == '__main__':
    main()
