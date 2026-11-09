#!/usr/bin/env python3
"""Fit a six-way object classifier and score the same actual detector proposals."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

import cv2
import numpy as np
import torch
from torch.utils.data import Dataset, DataLoader

from native_refiner import crop_tensor
from native_six_refiner import build_six_refiner
from train_native import CLASSES, ROOT, Samples, metrics, overlap


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


class SixObjects(Dataset):
    contexts = (1.15, 1.4, 1.8)

    def __init__(self, data):
        self.data = data
        doc = json.loads((data / 'instances_train.json').read_bytes())
        images = {row['id']: row for row in doc['images']}
        self.rows = []
        for annotation in doc['annotations']:
            row = images[annotation['image_id']]
            category = annotation['category_id'] - 1
            if not 0 <= category < 6 or category not in row['supervised_classes']:
                raise ValueError('Expected an explicitly annotated one-of-six training object')
            x, y, width, height = annotation['bbox']
            if width <= 0 or height <= 0:
                raise ValueError('Invalid training object box')
            self.rows.append(dict(file_name=row['file_name'], width=row['width'], height=row['height'],
                box=[x, y, x + width, y + height], target=category, source=row['source'],
                group=row['group'], annotation_id=annotation['id']))

    def __len__(self):
        return len(self.rows) * len(self.contexts)

    def __getitem__(self, index):
        row = self.rows[index // len(self.contexts)]
        image = cv2.imread(str(self.data / row['file_name']))
        if image is None or image.shape[:2] != (row['height'], row['width']):
            raise ValueError('Training source geometry differs')
        return crop_tensor(image, row['box'], context=self.contexts[index % len(self.contexts)]), row['target']


def unique_objects(predictions):
    pending = sorted(predictions, key=lambda row: -row['confidence'])
    result = []
    while pending and len(result) < 100:
        chosen = pending.pop(0)
        result.append(chosen)
        if pending:
            iou = overlap(np.asarray(chosen['bbox_original']), np.asarray([row['bbox_original'] for row in pending]))
            pending = [row for row, value in zip(pending, iou) if value <= .6]
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--pretrained', type=Path, required=True)
    parser.add_argument('--proposals', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    torch.manual_seed(20261108)
    torch.set_num_threads(4)
    cv2.setNumThreads(1)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    manifest = json.loads((args.data / 'manifest.json').read_bytes())
    if not manifest['training_eligible'] or (args.data / 'REVOCATION.json').exists():
        raise ValueError('Finalized training data required')
    protected = manifest['preserved_split_sha256']
    for name, digest in protected.items():
        if sha(args.data / name) != digest:
            raise ValueError('Protected evaluation annotation changed')
    reference = json.loads((args.proposals.parent / 'comparison.json').read_bytes())
    if reference['annotations_sha256'] != sha(args.data / 'instances_val.json'):
        raise ValueError('Expected actual fixed-validation proposals')
    trace = {row['file_name']: row['image_sha256'] for row in reference['trace']}
    proposals = json.loads(args.proposals.read_bytes())
    validation = Samples(args.data, 'val')
    if not isinstance(proposals, list) or len(proposals) != len(validation):
        raise ValueError('Expected flat fixed-validation proposal rows')
    args.output.mkdir(parents=True, exist_ok=False)
    started = time.monotonic()
    model = build_six_refiner(ROOT / 'runtime/fcos_selftest_20261107/Heal-main', args.pretrained).cuda().eval()
    objects = SixObjects(args.data)
    source_images = {row['file_name']: sha(args.data / row['file_name']) for row in objects.rows}
    features, targets = [], []
    with torch.no_grad():
        loader = DataLoader(objects, batch_size=32, num_workers=2, shuffle=False)
        for index, (image, target) in enumerate(loader):
            values = model.pool(model.backbone(image.cuda())[-1]).flatten(1).cpu()
            if not torch.isfinite(values).all():
                raise ValueError('Nonfinite actual training feature')
            features.append(values)
            targets.append(target)
            if index % 40 == 0:
                print(json.dumps(dict(stage='actual_training_features', batch=index, elapsed_s=time.monotonic() - started)), flush=True)
    features, targets = torch.cat(features), torch.cat(targets)
    if set(targets.tolist()) != set(range(6)):
        raise ValueError('Training requires all six object classes')
    np.savez_compressed(args.output / 'training_features.npz', features=features.numpy(), targets=targets.numpy())
    mean, scale = features.mean(0), features.std(0, unbiased=False).clamp_min(1e-6)
    normalized = (features - mean) / scale
    classifier = torch.nn.Linear(384, 6)
    torch.nn.init.zeros_(classifier.weight)
    torch.nn.init.zeros_(classifier.bias)
    weights = len(targets) / (6 * torch.bincount(targets).float())
    optimizer = torch.optim.Adam(classifier.parameters(), lr=.02)
    fitting = []
    for step in range(1200):
        optimizer.zero_grad(set_to_none=True)
        logits = classifier(normalized)
        loss = torch.nn.functional.cross_entropy(logits, targets, weight=weights) + .001 * classifier.weight.square().sum()
        if not torch.isfinite(loss):
            raise ValueError('Nonfinite six-class fitting loss')
        loss.backward()
        if not all(torch.isfinite(value.grad).all() for value in classifier.parameters()):
            raise ValueError('Nonfinite six-class fitting gradient')
        optimizer.step()
        if step % 200 == 0 or step == 1199:
            fitting.append(dict(step=step, loss=float(loss.detach()), crop_accuracy=float((logits.argmax(1) == targets).float().mean())))
    with torch.no_grad():
        weight = classifier.weight / scale[None]
        bias = classifier.bias - weight @ mean
        model.classifier.weight.copy_(weight[:, :, None, None].cuda())
        model.classifier.bias.copy_(bias.cuda())
        difference = float((features @ weight.t() + bias - classifier(normalized)).abs().max())
        if difference > 1e-4:
            raise ValueError('Six-class affine fold differs')
    checkpoint = args.output / 'fitted.pt'
    torch.save(dict(state_dict=model.state_dict(), classes=CLASSES, trained=True,
        model_kind='six_exclusive_roi_classifier', data_manifest_sha256=sha(args.data / 'manifest.json'),
        training_objects=len(objects.rows), source_images=source_images, fit_trace=fitting), checkpoint)
    predictions, classified = [], 0
    actual_cuda_controls = []
    with torch.no_grad():
        for index, (row, existing) in enumerate(zip(validation.rows, proposals)):
            path = args.data / row['file_name']
            if sha(path) != trace[row['file_name']]:
                raise ValueError('Validation source pixels differ from actual proposals')
            image = cv2.imread(str(path))
            updated = copy.deepcopy(existing)
            valid = []
            for proposal in updated:
                x, y, right, bottom = proposal['bbox_original']
                if right <= x or bottom <= y:
                    proposal['confidence'] = 0.
                    continue
                valid.append(proposal)
            for first in range(0, len(valid), 32):
                batch = valid[first:first + 32]
                inputs = torch.stack([crop_tensor(image, value['bbox_original'], context=1.4) for value in batch]).cuda()
                raw_features = model.pool(model.backbone(inputs)[-1]).flatten(1)
                logits = model.classifier(raw_features[:, :, None, None]).flatten(1)
                if len(actual_cuda_controls) < 3:
                    expected = classifier(((raw_features.cpu() - mean) / scale))
                    error = float((logits.cpu() - expected).abs().max())
                    torch.testing.assert_close(logits.cpu(), expected, atol=1e-4, rtol=1e-4)
                    actual_cuda_controls.append(error)
                if not torch.isfinite(logits).all():
                    raise ValueError('Nonfinite actual six-class CUDA predictions')
                probabilities = logits.softmax(1).cpu().numpy()
                for proposal, probability in zip(batch, probabilities):
                    previous = proposal['class_id']
                    category = int(probability.argmax())
                    proposal.update(detector_class_id=previous, detector_confidence=proposal['confidence'],
                        class_id=category, class_name=CLASSES[category], is_trash=category != 5,
                        six_class_probabilities=probability.tolist(),
                        confidence=float(proposal['confidence'] * probability[category]))
                    classified += 1
            predictions.append(unique_objects(updated))
            if index % 25 == 0:
                print(json.dumps(dict(stage='actual_six_class_validation', image=index, classified=classified)), flush=True)
    predictions_path = args.output / 'predictions.json'
    predictions_path.write_text(json.dumps(predictions))
    with (args.output / 'coco.log').open('w') as log:
        subprocess.run([sys.executable, str(Path(__file__).with_name('audit_operating_points.py')),
            '--annotations', str(args.data / 'instances_val.json'), '--predictions', str(predictions_path),
            '--output', str(args.output / 'coco.json')], check=True, stdout=log, stderr=subprocess.STDOUT)
    report = dict(status='complete', model_kind='six_exclusive_roi_classifier', classes=CLASSES,
        training_objects=len(objects.rows), training_crops=len(objects), class_object_counts=torch.bincount(targets).div(3).tolist(),
        training_data_sha256=sha(args.data / 'manifest.json'), pretrained_sha256=sha(args.pretrained),
        checkpoint_sha256=sha(checkpoint), validation_images=len(validation), classified_proposals=classified,
        proposals_sha256=sha(args.proposals), protected_split_sha256=protected,
        original=metrics(validation, proposals), refined=metrics(validation, predictions),
        fitting=fitting, folded_max_abs=difference, actual_cuda_fold_controls=actual_cuda_controls,
        rule='Every valid detected object competes across six mutually exclusive softmax classes. One argmax label; score=detector_score*class_probability; class-agnosticIoU.6NMS. Existing detector decides candidate presence. Person remains class5/is_trashfalse.',
        elapsed_s=time.monotonic() - started,
        scope='Frozen official FCOSv4 ROI backbone, train-only positive object CE head. Actual CUDA feature extraction/inference and COCO on fixed val. No final-test scoring, production selection, BPU or vehicle GT claim.')
    sources = [Path(__file__), Path(__file__).with_name('native_six_refiner.py'), Path(__file__).with_name('native_refiner.py')]
    report['source_sha256'] = {str(path.resolve()): sha(path) for path in sources}
    (args.output / 'comparison.json').write_text(json.dumps(report, indent=2))
    for path in sources:
        (args.output / path.name).write_bytes(path.read_bytes())
    print(json.dumps(dict(status='complete', focus_ap50={name: report['refined']['per_class'][name]['ap50'] for name in ['cigarette', 'paper']}, elapsed_s=report['elapsed_s'])), flush=True)


if __name__ == '__main__':
    main()
