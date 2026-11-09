#!/usr/bin/env python3
"""Fit train-only fixed-backbone spatial ROI classification and box regression."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import time

import cv2
import numpy as np
import torch
from torch.utils.data import DataLoader, Dataset

from fcos_cascade_ops import prepare_roi
from native_refiner import build_refiner, crop_tensor
from native_spatial_refiner import SpatialRefiner, OUTPUT_ROLES, crop_geometry, encode_box, decode_box, spatial_features
from train_native import Samples, metrics, overlap


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


class Regions(Dataset):
    """Three deterministic proposal perturbations per known training region."""
    def __init__(self, manifest):
        self.data = Path(manifest['data'])
        self.records = manifest['records']
        self.entries = []
        for ordinal, row in enumerate(self.records):
            x, y, right, bottom = row['bbox_xyxy']
            cx, cy = (x + right) / 2, (y + bottom) / 2
            width, height = right - x, bottom - y
            long_side = max(width, height)
            for view in range(3):
                proposal = np.array([x, y, right, bottom], np.float64)
                context = 1.4
                object_box = row.get('gt_object_box', True)
                if object_box and view:
                    rng = np.random.RandomState(20261108 + ordinal * 3 + view)
                    pw, ph = np.array([width, height]) * np.exp(rng.uniform(-.2, .2, size=2))
                    px, py = np.array([cx, cy]) + rng.uniform(-.15, .15, size=2) * long_side
                    proposal = np.array([px - pw / 2, py - ph / 2, px + pw / 2, py + ph / 2])
                elif not object_box:
                    context = [1.15, 1.4, 1.8][view]
                geometry = crop_geometry(proposal, context)
                regression = object_box and row['target'] in [0, 1]
                target = encode_box(row['bbox_xyxy'], geometry) if regression else np.zeros(4, np.float32)
                self.entries.append(dict(record_index=ordinal, view=view, proposal=proposal.tolist(),
                    context=context, geometry=geometry, regression=regression, box_target=target.tolist()))

    def __len__(self):
        return len(self.entries)

    def __getitem__(self, index):
        entry = self.entries[index]
        row = self.records[entry['record_index']]
        image = cv2.imread(str(self.data / row['file_name']))
        if image is None or image.shape[:2] != (row['height'], row['width']):
            raise ValueError('Training source geometry changed')
        return (crop_tensor(image, entry['proposal'], context=entry['context']), row['target'],
                torch.tensor(entry['box_target']), entry['regression'])


def verify_training_pixels(regions):
    checks = []
    # Include the last classifier-only negative and an arbitrary new photograph.
    indices = sorted(set([0, 1, 2, len(regions) // 2, len(regions) - 1,
        next(i for i, entry in enumerate(regions.entries)
             if regions.records[entry['record_index']]['source'] == 'hasegawa_manual')]))
    for index in indices:
        entry = regions.entries[index]
        row = regions.records[entry['record_index']]
        image = cv2.imread(str(regions.data / row['file_name']))
        expected = regions[index][0].numpy()
        stream = prepare_roi(image, entry['proposal'], context=entry['context'])
        payload = np.frombuffer(stream, np.uint8)
        count, size = 224 * 224, 224
        y = payload[:count].reshape(size, size)
        uv = payload[count:].reshape(size // 2, size // 2, 2)
        actual = (np.stack([y, uv[:, :, 0].repeat(2, 0).repeat(2, 1),
            uv[:, :, 1].repeat(2, 0).repeat(2, 1)]).astype(np.float32) - 128.) / 128.
        np.testing.assert_array_equal(actual, expected)
        error = None
        if entry['regression']:
            decoded = decode_box(entry['box_target'], entry['geometry'], row['width'], row['height'])
            target = np.clip(row['bbox_xyxy'], [0, 0, 0, 0], [row['width'], row['height']] * 2)
            np.testing.assert_allclose(decoded, target, atol=.001, rtol=1e-6)
            error = float(np.max(np.abs(np.asarray(decoded) - target)))
        checks.append(dict(index=index, file_name=row['file_name'], context=entry['context'],
            geometry=entry['geometry'], normalized_tensor_sha256=hashlib.sha256(actual.tobytes()).hexdigest(),
            nv12_sha256=hashlib.sha256(stream).hexdigest(), target_roundtrip_max_abs_px=error))
    return checks


def focus_nms(predictions):
    result = [row for row in predictions if row['class_id'] not in [0, 1]]
    for category in [0, 1]:
        pending = sorted([row for row in predictions if row['class_id'] == category], key=lambda row: -row['confidence'])
        while pending:
            chosen = pending.pop(0)
            if chosen['bbox_original'][2] <= chosen['bbox_original'][0] or chosen['bbox_original'][3] <= chosen['bbox_original'][1]:
                continue
            result.append(chosen)
            if pending:
                ious = overlap(np.asarray(chosen['bbox_original']), np.asarray([row['bbox_original'] for row in pending]))
                pending = [row for row, iou in zip(pending, ious) if iou <= .6]
    return result


def fit_heads(gap, spatial, labels, targets, masks, steps):
    feature_stats = {name: (value.mean(0), value.std(0, unbiased=False).clamp_min(.001))
                     for name, value in [('gap', gap), ('spatial', spatial)]}
    normalized = {name: (value - feature_stats[name][0]) / feature_stats[name][1]
                  for name, value in [('gap', gap), ('spatial', spatial)]}
    target_mean = torch.stack([targets[masks & (labels == category)].mean(0) for category in [0, 1]])
    target_scale = torch.stack([targets[masks & (labels == category)].std(0, unbiased=False).clamp_min(.05) for category in [0, 1]])
    heads = {'gap': torch.nn.Linear(384, 3), 'spatial': torch.nn.Linear(3456, 11)}
    for head in heads.values():
        with torch.no_grad():
            head.weight.zero_()
            head.bias.zero_()
    optimizers = {name: torch.optim.AdamW(head.parameters(), lr=.003, weight_decay=.01) for name, head in heads.items()}
    weights = len(labels) / (3 * torch.bincount(labels).float())
    generator = torch.Generator().manual_seed(20261108)
    trace = []
    for step in range(steps):
        indices = torch.randint(len(labels), (256,), generator=generator)
        cls = labels[indices]
        row = dict(step=step)
        for name, head in heads.items():
            optimizers[name].zero_grad(set_to_none=True)
            values = head(normalized[name][indices])
            classification = torch.nn.functional.cross_entropy(values[:, :3], cls, weight=weights)
            regression = values.new_zeros(())
            if name == 'spatial':
                good = masks[indices]
                classes = cls[good]
                expected = (targets[indices][good] - target_mean[classes]) / target_scale[classes]
                actual = values[:, 3:].reshape(-1, 2, 4)[good, classes]
                regression = torch.nn.functional.smooth_l1_loss(actual, expected)
            loss = classification + .5 * regression
            if not torch.isfinite(loss):
                raise ValueError('Nonfinite actual linear fitting loss')
            loss.backward()
            if not all(torch.isfinite(parameter.grad).all() for parameter in head.parameters()):
                raise ValueError('Nonfinite actual fitted gradient')
            optimizers[name].step()
            row[name] = dict(classification_loss=float(classification.detach()), box_loss=float(regression.detach()))
        if step % 200 == 0 or step == steps - 1:
            trace.append(row)
            print(json.dumps(dict(stage='fit_heads', **row)), flush=True)
    folded = {}
    for name, head in heads.items():
        mean, scale = feature_stats[name]
        with torch.no_grad():
            weight, bias = head.weight.clone(), head.bias.clone()
            if name == 'spatial':
                output_scale = torch.cat([torch.ones(3), target_scale.flatten()])
                output_mean = torch.cat([torch.zeros(3), target_mean.flatten()])
                weight *= output_scale[:, None]
                bias = bias * output_scale + output_mean
            weight /= scale[None]
            bias -= weight @ mean
            features = gap if name == 'gap' else spatial
            actual = features @ weight.t() + bias
            expected = head(normalized[name])
            if name == 'spatial':
                expected = expected * output_scale + output_mean
            np.testing.assert_allclose(actual.numpy(), expected.detach().numpy(), atol=5e-4, rtol=5e-4)
            folded[name] = (weight, bias)
    return folded, trace, dict(feature_standard_deviation_min=.001,
        target_mean=target_mean.tolist(), target_scale=target_scale.tolist(),
        class_weights=weights.tolist(), steps=steps, batch_size=256,
        optimizer='AdamW lr.003 weight_decay.01; weighted3class CE +.5SmoothL1 for focus object GT only')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--manifest', type=Path, required=True)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--pretrained', type=Path, required=True)
    parser.add_argument('--proposals', type=Path, required=True)
    parser.add_argument('--steps', type=int, default=1200)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    torch.set_num_threads(4)
    cv2.setNumThreads(1)
    torch.manual_seed(20261108)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    manifest = json.loads(args.manifest.read_bytes())
    data = Path(manifest['data'])
    if not manifest['training_eligible'] or sha(data / 'manifest.json') != manifest['data_manifest_sha256']:
        raise ValueError('Finalized training region source required')
    for name, digest in manifest['protected_split_sha256'].items():
        if sha(data / name) != digest:
            raise ValueError('Protected evaluation identity changed')
    for name, digest in {row['file_name']: row['sha256'] for row in manifest['records']}.items():
        if sha(data / name) != digest:
            raise ValueError('Training source pixels changed')
    reference = json.loads((args.proposals.parent / 'comparison.json').read_bytes())
    if reference['annotations_sha256'] != sha(data / 'instances_val.json') or reference['checkpoint']['sha256'] != sha(args.pretrained):
        raise ValueError('Expected fixed-validation proposals and shared v4 backbone source')
    document = json.loads((data / 'instances_val.json').read_bytes())
    predictions = json.loads(args.proposals.read_bytes())['full']
    if len(predictions) != len(document['images']):
        raise ValueError('Incomplete fixed validation inputs')
    args.output.mkdir(parents=True, exist_ok=False)
    sources = [Path(__file__), Path(__file__).with_name('native_spatial_refiner.py'), Path(__file__).with_name('native_refiner.py')]
    for path in sources:
        (args.output / path.name).write_bytes(path.read_bytes())
    regions = Regions(manifest)
    pixel_checks = verify_training_pixels(regions)
    (args.output / 'training_crop_checks.json').write_text(json.dumps(pixel_checks, indent=2))
    (args.output / 'training_crop_geometry.json').write_text(json.dumps(regions.entries))
    base = build_refiner(args.source, args.pretrained).cuda().eval()
    gap, spatial, labels, targets, masks = [], [], [], [], []
    start = time.monotonic()
    with torch.no_grad():
        for index, (images, cls, boxes, valid) in enumerate(DataLoader(regions, batch_size=32, shuffle=False, num_workers=2)):
            features = base.backbone(images.cuda())[-1]
            if features.shape[1:] != (384, 7, 7) or not torch.isfinite(features).all():
                raise ValueError('Unexpected actual spatial backbone feature')
            gap.append(features.mean((2, 3)).cpu())
            spatial.append(spatial_features(features).cpu())
            labels.append(cls)
            targets.append(boxes)
            masks.append(valid)
            if index % 40 == 0:
                print(json.dumps(dict(stage='actual_train_features', batch=index, elapsed_s=time.monotonic() - start)), flush=True)
    gap, spatial, labels, targets, masks = [torch.cat(value) for value in [gap, spatial, labels, targets, masks]]
    np.savez_compressed(args.output / 'training_features.npz', gap=gap.numpy(), spatial=spatial.numpy(),
        labels=labels.numpy(), box_targets=targets.numpy(), regression_mask=masks.numpy())
    validation_gap, validation_spatial, mapping, geometry, source_images, invalid = [], [], [], [], [], []
    trace = {row['file_name']: row['image_sha256'] for row in reference['trace']}
    with torch.no_grad():
        for index, (row, detections) in enumerate(zip(document['images'], predictions)):
            path = data / row['file_name']
            if sha(path) != trace[row['file_name']]:
                raise ValueError('Actual proposal source pixels changed')
            image = cv2.imread(str(path))
            if image is None or image.shape[:2] != (row['height'], row['width']):
                raise ValueError('Proposal source geometry changed')
            source_images.append(dict(file_name=row['file_name'], sha256=trace[row['file_name']]))
            images, indices, shapes = [], [], []
            for j, detection in enumerate(detections):
                if detection['class_id'] not in [0, 1]:
                    continue
                box = detection['bbox_original']
                if box[2] <= box[0] or box[3] <= box[1]:
                    invalid.append((index, j))
                    continue
                images.append(crop_tensor(image, box))
                indices.append((index, j))
                shapes.append(crop_geometry(box))
            for first in range(0, len(images), 32):
                features = base.backbone(torch.stack(images[first:first + 32]).cuda())[-1]
                validation_gap.append(features.mean((2, 3)).cpu())
                validation_spatial.append(spatial_features(features).cpu())
                mapping.extend(indices[first:first + 32])
                geometry.extend(shapes[first:first + 32])
            if index % 25 == 0:
                print(json.dumps(dict(stage='actual_validation_features', image=index, rois=len(mapping))), flush=True)
    validation_gap, validation_spatial = torch.cat(validation_gap), torch.cat(validation_spatial)
    np.savez_compressed(args.output / 'validation_features.npz', gap=validation_gap.numpy(), spatial=validation_spatial.numpy())
    (args.output / 'validation_mapping.json').write_text(json.dumps(dict(mapping=mapping, geometry=geometry, invalid=invalid)))
    # Fitting and evaluation are completed below after both actual caches exist.
    finish(args, manifest, base, regions, gap, spatial, labels, targets, masks,
           validation_gap, validation_spatial, mapping, geometry, invalid, document, predictions, source_images, start)


def finish(args, manifest, base, regions, gap, spatial, labels, targets, masks,
           validation_gap, validation_spatial, mapping, geometry, invalid, document, predictions, source_images, start):
    folded, fit_trace, recipe = fit_heads(gap, spatial, labels, targets, masks, args.steps)
    spatial_model = SpatialRefiner(base.backbone).cuda().eval()
    with torch.no_grad():
        for name, model in [('gap', base), ('spatial', spatial_model)]:
            weight, bias = folded[name]
            model.classifier.weight.copy_(weight[:, :, None, None].cuda())
            model.classifier.bias.copy_(bias.cuda())
        outputs = dict(gap=validation_gap @ folded['gap'][0].t() + folded['gap'][1],
                       spatial=validation_spatial @ folded['spatial'][0].t() + folded['spatial'][1])
        cuda_checks = []
        for ordinal in [0, len(mapping) // 2, len(mapping) - 1]:
            image_index, detection_index = mapping[ordinal]
            row = document['images'][image_index]
            image = cv2.imread(str(Path(manifest['data']) / row['file_name']))
            crop = crop_tensor(image, predictions[image_index][detection_index]['bbox_original'])[None].cuda()
            errors = {}
            for name, model in [('gap', base), ('spatial', spatial_model)]:
                actual = model(crop).cpu().numpy()[0]
                expected = outputs[name][ordinal].numpy()
                np.testing.assert_allclose(actual, expected, atol=5e-4, rtol=5e-4)
                errors[name] = float(np.max(np.abs(actual - expected)))
            cuda_checks.append(dict(roi_ordinal=ordinal, maximum_absolute_cuda_logit_difference=errors))
    common = dict(classes=manifest['classes'], training_manifest_sha256=sha(args.manifest),
        pretrained_sha256=sha(args.pretrained), input_size=224, fit_trace=fit_trace,
        source_sha256={str(path): sha(path) for path in [Path(__file__), Path(__file__).with_name('native_spatial_refiner.py'),
            Path(__file__).with_name('native_refiner.py')]},
        training_recipe=recipe, cuda_checks=cuda_checks)
    checkpoints = {}
    for name, model in [('gap', base), ('spatial', spatial_model)]:
        directory = args.output / (name + '_model')
        directory.mkdir()
        metadata = dict(common, state_dict={key: value.detach().cpu().clone() for key, value in model.state_dict().items()})
        if name == 'gap':
            metadata.update(trained=True, model_kind='efficientnet_b3_gap_roi')
        else:
            # Distinct kind/flag prevents a legacy three-output loader from
            # silently accepting a classifier+geometry checkpoint.
            metadata.update(fit_completed=True, model_kind='efficientnet_b3_spatial3_box_v1',
                output_roles=OUTPUT_ROLES, pooling='AveragePool3,stride2 on7x7',
                box_encoding='class-specific center offsets from crop center, log widths/heights relative to integer crop side')
        destination = directory / 'fitted.pt'
        torch.save(metadata, destination)
        checkpoints[name] = dict(path=str(destination.resolve()), sha256=sha(destination))
    probabilities = {name: values[:, :3].softmax(1).numpy() for name, values in outputs.items()}
    results = {}
    original_metrics = metrics(Samples(Path(manifest['data']), 'val'), predictions)
    for mode in ['gap_control', 'spatial_class_only', 'spatial_geometry']:
        name = 'gap' if mode == 'gap_control' else 'spatial'
        refined = copy.deepcopy(predictions)
        for image_index, detection_index in invalid:
            refined[image_index][detection_index]['confidence'] = 0.
        box_updates = []
        for ordinal, (image_index, detection_index) in enumerate(mapping):
            row = document['images'][image_index]
            detection = refined[image_index][detection_index]
            category = detection['class_id']
            detection['original_confidence'] = detection['confidence']
            detection['refiner_probabilities'] = probabilities[name][ordinal].tolist()
            detection['confidence'] *= float(probabilities[name][ordinal][category])
            if mode == 'spatial_geometry':
                first = 3 + category * 4
                values = outputs['spatial'][ordinal, first:first + 4].numpy()
                before = detection['bbox_original']
                after = decode_box(values, geometry[ordinal], row['width'], row['height'])
                detection['original_bbox_original'] = before
                detection['bbox_original'] = after
                detection['spatial_box_values'] = values.tolist()
                box_updates.append(dict(image_index=image_index, detection_index=detection_index,
                    before=before, after=after, geometry=geometry[ordinal]))
        refined = [focus_nms(values) for values in refined]
        unchanged = all([row for row in before if row['class_id'] not in [0, 1]] ==
            [row for row in after if row['class_id'] not in [0, 1]] for before, after in zip(predictions, refined))
        if not unchanged:
            raise ValueError('Other four detection classes changed')
        directory = args.output / mode
        directory.mkdir()
        (directory / 'predictions.json').write_text(json.dumps(refined))
        if box_updates:
            (directory / 'box_updates.json').write_text(json.dumps(box_updates))
        report = dict(original=original_metrics, refined=metrics(Samples(Path(manifest['data']), 'val'), refined),
            other_four_exactly_unchanged=unchanged, evaluated_rois=len(mapping),
            training_manifest_sha256=sha(args.manifest), pretrained_sha256=sha(args.pretrained),
            checkpoint=checkpoints[name], proposals_sha256=sha(args.proposals),
            annotations_sha256=sha(Path(manifest['data']) / 'instances_val.json'),
            source_images=source_images, mode=mode, fit_recipe=recipe,
            score_rule='Original confidence times same-class three-way softmax; no category override or GT-based candidate filtering.',
            geometry_rule='Learned class-specific center/log-size output decoded through actual integer crop; focus-only NMS IoU.6.' if mode == 'spatial_geometry' else 'Original source boxes; focus-only NMS IoU.6.',
            scope='Fixed-val actual proposal scoring. GAP control and spatial variant share train crops/initialization/optimizer schedule. Geometry-on/off share the same fitted spatial model. No final tests, HBM result or production change.')
        (directory / 'comparison.json').write_text(json.dumps(report, indent=2))
        results[mode] = {key: value['ap50'] for key, value in report['refined']['per_class'].items()}
        print(json.dumps(dict(mode=mode, ap50=results[mode])), flush=True)
    summary = dict(results=results, training_regions=len(regions.records), training_crops=len(regions),
        regression_training_crops=int(masks.sum()), actual_validation_rois=len(mapping),
        training_manifest_sha256=sha(args.manifest), pretrained_sha256=sha(args.pretrained),
        proposals_sha256=sha(args.proposals), checkpoints=checkpoints, cuda_checks=cuda_checks,
        elapsed_s=time.monotonic() - start, fit_trace=fit_trace, recipe=recipe,
        environment=dict(torch=torch.__version__, numpy=np.__version__, opencv=cv2.__version__),
        scope='Train-only fixed-backbone actual feature extraction and linear fitting; same fixedval comparison, original final tests sealed. CPU fits experimental heads only; all learned layers target BPU deployment.')
    (args.output / 'comparison.json').write_text(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
