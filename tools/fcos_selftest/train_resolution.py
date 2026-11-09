#!/usr/bin/env python3
"""Explicit high-resolution FCOS fine-tuning without editing active trainers."""
import argparse
import collections
import hashlib
import json
import logging
from pathlib import Path
import random
import time

import cv2
import numpy as np
import torch
from torch.utils.data import DataLoader, WeightedRandomSampler

from native_float import build_model, checkpoint_with_metadata, training_losses, supervised_loss
from train_native import Samples, CLASSES, ROOT, collate, device_batch, metrics, nv12_tensor, save_checkpoint
from surround.fcos_decode import decode


class ResolutionSamples(Samples):
    """The existing legacy crop recipe with an explicit model pixel size."""
    def __init__(self, root, split, size, augment=False):
        super().__init__(root, split, augment=augment, focus=False)
        self.input_size = size
        self.cache = self.root / ('resized%d' % size)
        self.cache.mkdir(exist_ok=True)

    def __getitem__(self, index):
        row = self.rows[index]
        size = self.input_size
        path = self.root / row['file_name']
        cache = self.cache / (Path(row['file_name']).stem + '.png')
        scale = min(size / row['width'], size / row['height'])
        width, height = round(row['width'] * scale), round(row['height'] * scale)
        if cache.exists():
            image = cv2.imread(str(cache))
        else:
            original = cv2.imread(str(path))
            if original is None or original.shape[:2] != (row['height'], row['width']):
                raise ValueError('Training source geometry changed')
            image = cv2.resize(original, (width, height), interpolation=cv2.INTER_LINEAR)
            # Other workers can fill the same entry. Only complete PNGs become
            # visible, matching the established cache convention.
            import os
            temporary = cache.with_name(cache.stem + '.' + str(os.getpid()) + '.png')
            cv2.imwrite(str(temporary), image)
            temporary.replace(cache)
        if image is None or image.shape[:2] != (height, width):
            raise ValueError('Invalid resized training cache')
        boxes = np.asarray(self.boxes[row['id']], np.float32).reshape(-1, 5).copy()
        boxes[:, :4] *= np.array([width / row['width'], height / row['height']] * 2)
        if self.augment:
            if len(boxes) and random.random() < .4:
                original = cv2.imread(str(path))
                raw = np.asarray(self.boxes[row['id']], np.float32).reshape(-1, 5).copy()
                chosen = random.choice(raw)
                cx, cy = (chosen[:2] + chosen[2:4]) / 2
                side = min(row['width'], row['height']) * random.uniform(.35, .75)
                x0 = max(0, min(row['width'] - int(side), int(cx - side * random.uniform(.25, .75))))
                y0 = max(0, min(row['height'] - int(side), int(cy - side * random.uniform(.25, .75))))
                x1, y1 = min(row['width'], x0 + int(side)), min(row['height'], y0 + int(side))
                raw[:, [0, 2]] = np.clip(raw[:, [0, 2]] - x0, 0, x1 - x0)
                raw[:, [1, 3]] = np.clip(raw[:, [1, 3]] - y0, 0, y1 - y0)
                raw = raw[((raw[:, 2] - raw[:, 0]) >= 2) & ((raw[:, 3] - raw[:, 1]) >= 2)]
                image = cv2.resize(original[y0:y1, x0:x1], (size, size), interpolation=cv2.INTER_LINEAR)
                boxes = raw
                boxes[:, :4] *= np.array([size / (x1 - x0), size / (y1 - y0)] * 2)
                width = height = size
            if random.random() < .5:
                image = np.ascontiguousarray(image[:, ::-1])
                boxes[:, [0, 2]] = width - boxes[:, [2, 0]]
            if random.random() < .7:
                hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV).astype(np.float32)
                hsv[:, :, 1] *= random.uniform(.8, 1.2)
                hsv[:, :, 2] *= random.uniform(.8, 1.2)
                image = cv2.cvtColor(np.clip(hsv, 0, 255).astype(np.uint8), cv2.COLOR_HSV2BGR)
        padded = np.zeros((size, size, 3), np.uint8)
        padded[:height, :width] = image
        supervised = torch.zeros(6)
        supervised[row['supervised_classes']] = 1
        return dict(img=nv12_tensor(padded), boxes=torch.from_numpy(boxes[:, :4]),
            labels=torch.from_numpy(boxes[:, 4].astype(np.int64)), supervised=supervised,
            index=index, scale=[width / row['width'], height / row['height']], size=[width, height])


@torch.no_grad()
def evaluate(model, dataset, workers):
    model.eval()
    predictions = []
    for batch in DataLoader(dataset, batch_size=1, num_workers=workers, collate_fn=collate):
        outputs = model({'img': batch['img'].cuda()})
        raw = [value[0].float().cpu().numpy() for group in outputs for value in group]
        decoded = decode(raw, min_confidence=.05, strides=tuple(model.head.out_strides), input_size=dataset.input_size)
        row = batch['rows'][0]
        sx, sy = row['scale']
        width, height = row['size']
        for detection in decoded:
            box = np.array(detection['bbox_model_px'])
            box[[0, 2]] = np.clip(box[[0, 2]], 0, width) / sx
            box[[1, 3]] = np.clip(box[[1, 3]], 0, height) / sy
            detection['bbox_original'] = box.tolist()
        predictions.append(decoded)
    return metrics(dataset, predictions), predictions


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--init-checkpoint', type=Path, required=True)
    parser.add_argument('--source', type=Path, default=ROOT / 'runtime/fcos_selftest_20261107/Heal-main')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--size', type=int, choices=[896, 1280, 1536], default=1280)
    parser.add_argument('--epochs', type=int, default=12)
    parser.add_argument('--epoch-samples', type=int, default=1600)
    parser.add_argument('--batch-size', type=int, default=2)
    parser.add_argument('--workers', type=int, default=2)
    parser.add_argument('--lr', type=float, default=.00005)
    parser.add_argument('--smoke-steps', type=int, default=0)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    logging.getLogger().setLevel(logging.WARNING)
    torch.set_num_threads(2)
    cv2.setNumThreads(1)
    torch.backends.cuda.matmul.allow_tf32 = False
    torch.backends.cudnn.allow_tf32 = False
    random.seed(20261108)
    np.random.seed(20261108)
    torch.manual_seed(20261108)
    state, checkpoint = checkpoint_with_metadata(args.init_checkpoint)
    if checkpoint['architecture'] != 'official':
        raise ValueError('This controlled resolution run uses the original official architecture')
    model = build_model(args.source)
    model.load_state_dict(state, strict=True)
    model.cuda()
    train = ResolutionSamples(args.data, 'train', args.size, augment=True)
    val = ResolutionSamples(args.data, 'val', args.size)
    counts = collections.Counter()
    presence = [set(int(box[4]) for box in train.boxes[row['id']]) for row in train.rows]
    for labels in presence:
        counts.update(labels)
    negative_count = sum(not labels for labels in presence)
    priorities = [3., 3., 1., 1., 1., 1.]
    weights = [sum(priorities[category] / counts[category] for category in labels)
        if labels else 1. / max(1, negative_count) for labels in presence]
    sampler = WeightedRandomSampler(weights, args.epoch_samples, replacement=True)
    if args.smoke_steps:
        representatives = [next(index for index, labels in enumerate(presence) if category in labels) for category in range(6)]
        representatives.append(next(index for index, labels in enumerate(presence) if not labels))
        sampler = (representatives * args.smoke_steps * args.batch_size)[:args.smoke_steps * args.batch_size]
    loader = DataLoader(train, batch_size=args.batch_size, sampler=sampler, num_workers=args.workers,
        collate_fn=collate, pin_memory=True)
    losses = training_losses(tuple(model.head.out_strides))
    optimizer = torch.optim.AdamW([dict(params=model.backbone.parameters(), lr=args.lr * .1),
        dict(params=model.neck.parameters(), lr=args.lr * .5), dict(params=model.head.parameters(), lr=args.lr)], weight_decay=.0001)
    scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, T_max=args.epochs, eta_min=args.lr * .01)
    source_records = []
    for path in [Path(__file__), Path(__file__).with_name('train_native.py'), Path(__file__).with_name('native_float.py'),
                 ROOT / 'distribution/j6m_bpu_navigation/surround/fcos_decode.py']:
        relative = path.resolve().relative_to(ROOT)
        destination = args.output / 'source' / relative
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_bytes(path.read_bytes())
        source_records.append(dict(path=str(relative), sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
    (args.output / 'source_manifest.json').write_text(json.dumps(source_records, indent=2))
    started, steps = time.monotonic(), 0
    run = dict(status='running', args={key: str(value) if isinstance(value, Path) else value for key, value in vars(args).items()},
        classes=CLASSES, architecture='official', input_size=args.size, initialization=checkpoint,
        data_manifest_sha256=hashlib.sha256((args.data / 'manifest.json').read_bytes()).hexdigest(),
        annotations_sha256=hashlib.sha256((args.data / 'instances_val.json').read_bytes()).hexdigest(),
        environment=dict(torch=torch.__version__, opencv=cv2.__version__, numpy=np.__version__, tf32=False),
        recipe='Legacy40% source-resolution crops, fixed BN statistics, focus3:3:1:1:1:1 sampling, known matched-positive class separation, FP32 AdamW.',
        scope='Separate high-resolution training recipe on fixed canonical train/val. Original trainers unchanged; no final-test, ROS or vehicle operation.')
    def save_run():
        (args.output / 'run.json').write_text(json.dumps(run, indent=2))
    def score(validation):
        values = validation['per_class']
        return .5 * validation['mean_ap50'] + .25 * (values['cigarette']['ap50'] + values['paper']['ap50'])
    baseline = json.loads((ROOT / 'config/fcos_optimization_goal.json').read_bytes())['current_baseline']['validation_ap50']
    def eligible(validation):
        return all(validation['per_class'][name]['ap50'] >= baseline[name] - .03 for name in CLASSES[2:])
    save_run()
    best = -1.
    if not args.smoke_steps:
        validation, predictions = evaluate(model, val, args.workers)
        (args.output / 'baseline.json').write_text(json.dumps(validation, indent=2))
        best = score(validation) if eligible(validation) else -1.
        save_checkpoint(args.output / 'best.pt', state_dict=model.state_dict(), epoch=0, classes=CLASSES, validation=validation, run=run)
        (args.output / 'best_predictions.json').write_text(json.dumps(dict(full=predictions)))
    for epoch in range(args.epochs):
        model.train()
        for module in model.modules():
            if isinstance(module, torch.nn.modules.batchnorm._BatchNorm):
                module.eval()
        totals = collections.Counter()
        epoch_started = time.monotonic()
        for batch_index, batch in enumerate(loader):
            data, supervision = device_batch(batch)
            optimizer.zero_grad(set_to_none=True)
            outputs = model({'img': data['img']})
            values = supervised_loss(outputs, data, supervision, losses, exclusive_positives=True)
            loss = sum(values.values())
            if not torch.isfinite(loss):
                raise ValueError('Non-finite high-resolution loss')
            loss.backward()
            norm = torch.nn.utils.clip_grad_norm_(model.parameters(), 10.)
            if not torch.isfinite(norm):
                raise ValueError('Non-finite high-resolution gradient')
            optimizer.step()
            steps += 1
            for key, value in values.items():
                totals[key] += float(value.detach())
            if batch_index % 20 == 0 or args.smoke_steps:
                print(json.dumps(dict(epoch=epoch + 1, batch=batch_index, steps=steps, loss=float(loss.detach()),
                    components={key: float(value.detach()) for key, value in values.items()}, gradient_norm=float(norm),
                    elapsed_s=time.monotonic() - started, peak_cuda_bytes=torch.cuda.max_memory_allocated())), flush=True)
            if args.smoke_steps and steps >= args.smoke_steps:
                run.update(status='smoke_passed', steps=steps, elapsed_s=time.monotonic() - started)
                save_run()
                return
        scheduler.step()
        validation, predictions = evaluate(model, val, args.workers)
        record = dict(epoch=epoch + 1, seconds=time.monotonic() - epoch_started,
            loss={key: value / len(loader) for key, value in totals.items()}, validation=validation,
            eligible_other_four_classes=eligible(validation))
        with (args.output / 'epochs.jsonl').open('a') as stream:
            stream.write(json.dumps(record) + '\n')
        state = dict(state_dict=model.state_dict(), epoch=epoch + 1, classes=CLASSES, validation=validation, run=run)
        save_checkpoint(args.output / ('epoch_%02d.pt' % (epoch + 1)), **state)
        save_checkpoint(args.output / 'last.pt', optimizer=optimizer.state_dict(), scheduler=scheduler.state_dict(), **state)
        if eligible(validation) and score(validation) > best:
            best = score(validation)
            save_checkpoint(args.output / 'best.pt', **state)
            (args.output / 'best_predictions.json').write_text(json.dumps(dict(full=predictions)))
        run.update(completed_epochs=epoch + 1, best_selection_score=best, elapsed_s=time.monotonic() - started)
        save_run()
        print(json.dumps(record), flush=True)
    run.update(status='float_training_complete', elapsed_s=time.monotonic() - started)
    save_run()


if __name__ == '__main__':
    main()
