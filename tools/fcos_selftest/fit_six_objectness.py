#!/usr/bin/env python3
"""Six exclusive classes plus a separate learned target-presence probability."""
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

from fit_six_class_refiner import SixObjects, unique_objects
from native_refiner import build_refiner, crop_tensor
from train_native import CLASSES, ROOT, Samples, metrics


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def key(row):
    return row['file_name'], tuple(row['box']), row['target'], row['source'], row['group']


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--previous-data', type=Path, required=True)
    parser.add_argument('--previous-fit', type=Path, required=True)
    parser.add_argument('--negative-manifest', type=Path, required=True)
    parser.add_argument('--negative-fit', type=Path, required=True)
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
    previous = json.loads((args.previous_fit / 'comparison.json').read_bytes())
    negative_fit = json.loads((args.negative_fit / 'comparison.json').read_bytes())
    negative_meta = json.loads((args.negative_fit / 'fit.json').read_bytes())
    negative_manifest = json.loads(args.negative_manifest.read_bytes())
    if (not manifest['training_eligible'] or previous['training_data_sha256'] != sha(args.previous_data / 'manifest.json')
            or previous['pretrained_sha256'] != sha(args.pretrained)
            or negative_fit['pretrained_sha256'] != sha(args.pretrained)
            or negative_fit['training_manifest_sha256'] != sha(args.negative_manifest)
            or negative_meta['feature_npz_sha256'] != sha(args.negative_fit / 'training_features.npz')):
        raise ValueError('Actual frozen-backbone source features required')
    for name, digest in manifest['preserved_split_sha256'].items():
        if sha(args.data / name) != digest:
            raise ValueError('Protected evaluation annotation changed')
    objects, old_objects = SixObjects(args.data), SixObjects(args.previous_data)
    old_lookup = {key(row): i for i, row in enumerate(old_objects.rows)}
    if len(old_lookup) != len(old_objects.rows):
        raise ValueError('Ambiguous previous frozen-feature object key')
    old_features = np.load(args.previous_fit / 'training_features.npz')
    if old_features['features'].shape != (len(old_objects), 384):
        raise ValueError('Previous actual feature shape differs')
    indices = [old_lookup[key(row)] * 3 + context for row in objects.rows for context in range(3)]
    positive = torch.from_numpy(old_features['features'][indices].copy())
    targets = torch.tensor([row['target'] for row in objects.rows for _ in range(3)], dtype=torch.long)
    if not np.array_equal(old_features['targets'][indices], targets.numpy()):
        raise ValueError('Retained feature target identity differs')
    # Only known author object classes outside the requested six may train
    # absence. A leaf/stone/bottle/person or an unknown region is never an
    # absence label merely because it was 'other' in the old three-way head.
    allowed = {'TACO:Drink can', 'TACO:Food Can', 'TACO:Metal bottle cap', 'TACO:Plastic bottle cap',
        'TACO:Pop tab', 'TACO:Scrap metal', 'TACO:Plastic straw', 'TACO:Disposable plastic cup',
        'TACO:Plastic lid', 'TACO:Plastic film', 'TACO:Other plastic wrapper',
        'TACO:Single-use carrier bag', 'TACO:Garbage bag', 'TACO:Plastic utensils',
        'TACO:Plastic glooves', 'TACO:Rope & strings', 'TACO:Glass cup', 'TACO:Aerosol',
        'Road:Can', 'Road:Plastic Bag'}
    doc = json.loads((args.data / 'instances_train.json').read_bytes())
    image_ids = {row['id']: row['file_name'] for row in doc['images']}
    known_boxes = {}
    for annotation in doc['annotations']:
        x, y, w, h = annotation['bbox']
        known_boxes.setdefault(image_ids[annotation['image_id']], []).append([x, y, x + w, y + h])
    negatives = []
    for i, row in enumerate(negative_manifest['records']):
        provenance = row['provenance']
        if provenance['kind'] != 'original_author_non_focus_object' or provenance.get('category') not in allowed:
            continue
        if sha(args.data / row['file_name']) != row['sha256']:
            raise ValueError('Known-absence source image differs')
        x, y, right, bottom = row['bbox_xyxy']
        side = max(24, int(np.ceil(max(right - x, bottom - y) * 1.8)))
        cx, cy = (x + right) / 2, (y + bottom) / 2
        context_box = [cx - side / 2, cy - side / 2, cx + side / 2, cy + side / 2]
        if any(min(context_box[2], b[2]) > max(context_box[0], b[0])
                and min(context_box[3], b[3]) > max(context_box[1], b[1])
                for b in known_boxes.get(row['file_name'], [])):
            continue
        negatives.append((i, row))
    if not negatives:
        raise ValueError('Need known author outside-task objects with no labeled target in crop')
    cached_negative = np.load(args.negative_fit / 'training_features.npz')
    negative_indices = [i * 3 + context for i, _ in negatives for context in range(3)]
    negative = torch.from_numpy(cached_negative['features'][negative_indices].copy())
    args.output.mkdir(parents=True, exist_ok=False)
    started = time.monotonic()
    model = build_refiner(ROOT / 'runtime/fcos_selftest_20261107/Heal-main', args.pretrained).cuda().eval()
    model.classifier = torch.nn.Conv2d(384, 7, 1).cuda()
    controls = []
    with torch.no_grad():
        for positive_index in [0, len(objects.rows) // 2, len(objects.rows) - 1]:
            row = objects.rows[positive_index]
            image = cv2.imread(str(args.data / row['file_name']))
            inputs = torch.stack([crop_tensor(image, row['box'], context=c) for c in SixObjects.contexts]).cuda()
            actual = model.pool(model.backbone(inputs)[-1]).flatten(1).cpu()
            expected = positive[positive_index * 3:positive_index * 3 + 3]
            torch.testing.assert_close(actual, expected, atol=2e-5, rtol=2e-5)
            controls.append(dict(kind='retained_positive', max_abs=float((actual - expected).abs().max())))
        for j in [0, len(negatives) // 2, len(negatives) - 1]:
            _, row = negatives[j]
            image = cv2.imread(str(args.data / row['file_name']))
            inputs = torch.stack([crop_tensor(image, row['bbox_xyxy'], context=c) for c in SixObjects.contexts]).cuda()
            actual = model.pool(model.backbone(inputs)[-1]).flatten(1).cpu()
            expected = negative[j * 3:j * 3 + 3]
            torch.testing.assert_close(actual, expected, atol=2e-5, rtol=2e-5)
            controls.append(dict(kind='known_absence', max_abs=float((actual - expected).abs().max())))
    # No learned weights from the prior excluded candidate are reused. Only
    # exact retained inputs' independently checked frozen-backbone features.
    features = torch.cat([positive, negative])
    mean, scale = positive.mean(0), positive.std(0, unbiased=False).clamp_min(1e-6)
    normalized = (features - mean) / scale
    head = torch.nn.Linear(384, 7)
    torch.nn.init.zeros_(head.weight)
    torch.nn.init.zeros_(head.bias)
    weights = len(targets) / (6 * torch.bincount(targets).float())
    optimizer = torch.optim.Adam(head.parameters(), lr=.02)
    presence = torch.cat([torch.ones(len(positive)), torch.zeros(len(negative))])
    fitting = []
    for step in range(1200):
        optimizer.zero_grad(set_to_none=True)
        logits = head(normalized)
        category_loss = torch.nn.functional.cross_entropy(logits[:len(positive), :6], targets, weight=weights)
        binary = torch.nn.functional.binary_cross_entropy_with_logits(logits[:, 6], presence, reduction='none')
        existence_loss = .5 * (binary[:len(positive)].mean() + binary[len(positive):].mean())
        loss = category_loss + existence_loss + .001 * head.weight.square().sum()
        if not torch.isfinite(loss):
            raise ValueError('Nonfinite six-class/presence fitting loss')
        loss.backward()
        if not all(torch.isfinite(value.grad).all() for value in head.parameters()):
            raise ValueError('Nonfinite actual fitting gradient')
        optimizer.step()
        if step % 200 == 0 or step == 1199:
            fitting.append(dict(step=step, class_loss=float(category_loss.detach()), presence_loss=float(existence_loss.detach())))
    with torch.no_grad():
        weight = head.weight / scale[None]
        bias = head.bias - weight @ mean
        expected = head(normalized)
        folded = features @ weight.t() + bias
        torch.testing.assert_close(folded, expected, atol=1e-4, rtol=1e-4)
        model.classifier.weight.copy_(weight[:, :, None, None].cuda())
        model.classifier.bias.copy_(bias.cuda())
    checkpoint = args.output / 'fitted.pt'
    torch.save(dict(state_dict=model.state_dict(), trained=True, classes=CLASSES,
        model_kind='six_exclusive_classes_plus_binary_presence', data_manifest_sha256=sha(args.data / 'manifest.json'),
        training_object_count=len(objects.rows), known_absence_objects=len(negatives)), checkpoint)
    validation = Samples(args.data, 'val')
    original = json.loads(args.proposals.read_bytes())
    reference = json.loads((args.proposals.parent / 'comparison.json').read_bytes())
    if reference['annotations_sha256'] != sha(args.data / 'instances_val.json') or len(original) != len(validation):
        raise ValueError('Actual fixed validation proposals required')
    trace = {row['file_name']: row['image_sha256'] for row in reference['trace']}
    predictions = {'six_class_only': [], 'six_class_presence': []}
    with torch.no_grad():
        for index, (row, proposals) in enumerate(zip(validation.rows, original)):
            path = args.data / row['file_name']
            if sha(path) != trace[row['file_name']]:
                raise ValueError('Validation source image changed')
            image = cv2.imread(str(path))
            updated = copy.deepcopy(proposals)
            valid = []
            for value in updated:
                x, y, right, bottom = value['bbox_original']
                if right <= x or bottom <= y:
                    value['confidence'] = 0.
                else:
                    valid.append(value)
            for first in range(0, len(valid), 32):
                batch = valid[first:first + 32]
                inputs = torch.stack([crop_tensor(image, value['bbox_original'], context=1.4) for value in batch]).cuda()
                logits = model(inputs)
                probability = logits[:, :6].softmax(1).cpu().numpy()
                object_probability = logits[:, 6].sigmoid().cpu().numpy()
                for value, probabilities, existence in zip(batch, probability, object_probability):
                    category = int(probabilities.argmax())
                    value.update(detector_class_id=value['class_id'], detector_confidence=value['confidence'],
                        class_id=category, class_name=CLASSES[category], is_trash=category != 5,
                        six_class_probabilities=probabilities.tolist(), target_presence_probability=float(existence),
                        confidence=float(value['confidence'] * probabilities[category]))
            predictions['six_class_only'].append(unique_objects(copy.deepcopy(updated)))
            for value in updated:
                value['confidence'] *= value.get('target_presence_probability', 0.)
            predictions['six_class_presence'].append(unique_objects(updated))
            if index % 25 == 0:
                print(json.dumps(dict(stage='actual_six_class_presence_validation', image=index)), flush=True)
    results = {}
    for mode, values in predictions.items():
        path = args.output / (mode + '_predictions.json')
        path.write_text(json.dumps(values))
        with (args.output / (mode + '_coco.log')).open('w') as log:
            subprocess.run([sys.executable, str(Path(__file__).with_name('audit_operating_points.py')),
                '--annotations', str(args.data / 'instances_val.json'), '--predictions', str(path),
                '--output', str(args.output / (mode + '_coco.json'))], check=True, stdout=log, stderr=subprocess.STDOUT)
        results[mode] = metrics(validation, values)
    report = dict(status='complete', classes=CLASSES, model_kind='six_exclusive_classes_plus_binary_presence',
        data=str(args.data.resolve()), data_manifest_sha256=sha(args.data / 'manifest.json'),
        checkpoint_sha256=sha(checkpoint), pretrained_sha256=sha(args.pretrained),
        training_objects=len(objects.rows), training_crops=len(positive), known_absence_objects=len(negatives),
        negative_records=[row for _, row in negatives], frozen_feature_cuda_checks=controls, fitting=fitting,
        retained_cache_sha256=sha(args.previous_fit / 'training_features.npz'),
        negative_cache_sha256=sha(args.negative_fit / 'training_features.npz'),
        previous_candidate_weights_reused=False, protected_split_sha256=manifest['preserved_split_sha256'],
        validation=results, elapsed_s=time.monotonic() - started,
        scope='Six output categories remain exclusive; seventh scalar is target-presence probability, not a new class. Fresh linear heads on checked frozen features; six unresolved source photos excluded. Actual CUDA validation, no final-test, BPU or vehicle claim.')
    sources = [Path(__file__), Path(__file__).with_name('fit_six_class_refiner.py'), Path(__file__).with_name('native_refiner.py')]
    report['source_sha256'] = {str(path.resolve()): sha(path) for path in sources}
    (args.output / 'comparison.json').write_text(json.dumps(report, indent=2))
    for path in sources:
        (args.output / path.name).write_bytes(path.read_bytes())
    print(json.dumps(dict(status='complete', focus_ap50={mode: {name: result['per_class'][name]['ap50'] for name in ['cigarette', 'paper']} for mode, result in results.items()})), flush=True)


if __name__ == '__main__':
    main()
