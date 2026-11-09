#!/usr/bin/env python3
"""Cache actual stride4 ROI features beside the proved frozen geometry cache."""
import argparse
import hashlib
import json
from pathlib import Path
import time

import cv2
import numpy as np
import torch
from torch.utils.data import DataLoader, Subset

from fit_spatial_refiner import Regions
from load_six_residual import load_folded_refiner
from native_refiner import crop_tensor
from native_spatial_refiner import spatial_features
from train_native import ROOT

WORK = ROOT / 'runtime/fcos_goal_20261108'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def local_features(stages):
    low = stages[1]
    if low.shape[1:] != (32, 56, 56):
        raise ValueError('Expected actual stride4 32x56x56 ROI backbone feature')
    # Fixed8x8 average pooling gives32x7x7. All operations are ordinary BPU
    # deployment operations; no adaptive geometry is learned on the CPU.
    return torch.nn.functional.avg_pool2d(low, 8, stride=8).flatten(1)


@torch.no_grad()
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    torch.set_num_threads(4)
    cv2.setNumThreads(1)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    args.output.mkdir(parents=True, exist_ok=False)
    started = time.monotonic()
    original = WORK / 'spatial_roi_refiner'
    reference = WORK / 'train_six_box_giou'
    source_path = WORK / 'spatial_roi_regions/manifest.json'
    source = json.loads(source_path.read_bytes())
    if not source['training_eligible']:
        raise ValueError('Train-only annotated geometry regions required')
    for name, digest in source['protected_split_sha256'].items():
        if sha(Path(source['data']) / name) != digest:
            raise ValueError('Protected split changed')
    old = json.loads((original / 'comparison.json').read_bytes())
    if old['training_manifest_sha256'] != sha(source_path):
        raise ValueError('Original actual spatial feature source changed')
    proof = json.loads((reference / 'run.json').read_bytes())
    if (proof['status'] != 'complete' or proof['frozen_training_feature_sha256'] != sha(original / 'training_features.npz')
            or proof['six_class_zero_delta_max_score_difference'] > 1e-6):
        raise ValueError('Completed actual six-way geometry control required')
    model_path = WORK / 'ptq_six_residual/export/full_float_model.pt'
    if sha(model_path) != proof['classifier_checkpoint_sha256']:
        raise ValueError('Frozen six-way model changed')
    model, _ = load_folded_refiner(model_path)
    model = model.cuda().eval()
    training = np.load(original / 'training_features.npz')
    active = np.flatnonzero(training['regression_mask'])
    dataset = Regions(source)
    expected_geometry = json.loads((original / 'training_crop_geometry.json').read_bytes())
    if dataset.entries != expected_geometry:
        raise ValueError('Source crop augmentation/ordering differs')
    for row in {r['file_name']: r for r in source['records']}.values():
        if sha(Path(source['data']) / row['file_name']) != row['sha256']:
            raise ValueError('Geometry training source pixels changed')
    run = dict(status='caching_training', model_checkpoint_sha256=sha(model_path),
        training_manifest_sha256=sha(source_path), original_training_features_sha256=sha(original / 'training_features.npz'),
        reference_validation_cache_sha256=sha(reference / 'validation_cache.json'),
        source_sha256=sha(__file__), protected_split_sha256=source['protected_split_sha256'],
        feature_shape=[32, 7, 7], pooling='actual stride4 32x56x56 -> fixed AvgPool8/stride8 ->1568',
        scope='Actual frozen-backbone CUDA spatial features, training and fixed val only; final tests sealed. No production, live sensors, ROS or vehicle control.')
    save = lambda: (args.output / 'manifest.json').write_text(json.dumps(run, indent=2))
    save()
    local, first, max_high, max_gap = [], 0, 0., 0.
    for batch, (inputs, labels, boxes, valid) in enumerate(DataLoader(Subset(dataset, active.tolist()),
            batch_size=32, shuffle=False, num_workers=2)):
        stages = model.backbone(inputs.cuda())
        high = spatial_features(stages[-1]).cpu().numpy()
        gap = model.pool(stages[-1]).flatten(1).cpu().numpy()
        indices = active[first:first + len(inputs)]
        expected_high, expected_gap = training['spatial'][indices], training['gap'][indices]
        np.testing.assert_allclose(high, expected_high, atol=1e-5, rtol=1e-5)
        np.testing.assert_allclose(gap, expected_gap, atol=1e-5, rtol=1e-5)
        np.testing.assert_array_equal(labels.numpy(), training['labels'][indices])
        np.testing.assert_array_equal(boxes.numpy(), training['box_targets'][indices])
        if not valid.all():
            raise ValueError('Only known object geometry may train this head')
        max_high = max(max_high, float(np.max(np.abs(high - expected_high))))
        max_gap = max(max_gap, float(np.max(np.abs(gap - expected_gap))))
        local.append(local_features(stages).cpu().numpy())
        first += len(inputs)
        if batch % 40 == 0:
            print(json.dumps(dict(stage='actual_training_low_features', batch=batch, crops=first,
                max_high=max_high, max_gap=max_gap, elapsed_s=time.monotonic() - started)), flush=True)
    path = args.output / 'training_local.npz'
    np.savez_compressed(path, local=np.concatenate(local), original_indices=active)
    run.update(status='caching_validation', training_crops=first, training_local_sha256=sha(path),
        training_high_control_max_abs=max_high, training_gap_control_max_abs=max_gap)
    save()
    records = json.loads((reference / 'validation_cache.json').read_bytes())['records']
    rows = [json.loads(line) for line in (WORK / 'six_validation_cache/index.jsonl').read_text().splitlines()]
    if len(rows) != len(records):
        raise ValueError('Complete actual fixed validation required')
    data = WORK / 'data_v17_eyad_identity'
    new_records, count, maximum = [], 0, 0.
    for i, (record, row) in enumerate(zip(records, rows)):
        if record['file_name'] != row['file_name'] or sha(data / row['file_name']) != row['image_sha256']:
            raise ValueError('Validation crop source/ordering changed')
        source_cache = reference / record['cache_file']
        if sha(source_cache) != record['cache_sha256']:
            raise ValueError('Actual reference spatial feature changed')
        expected = np.load(source_cache)
        image = cv2.imread(str(data / row['file_name']))
        local = []
        for first in range(0, len(row['valid_indices']), 32):
            indices = row['valid_indices'][first:first + 32]
            inputs = torch.stack([crop_tensor(image, row['proposals'][j]['bbox_original']) for j in indices]).cuda()
            stages = model.backbone(inputs)
            actual = spatial_features(stages[-1]).cpu().numpy()
            np.testing.assert_allclose(actual, expected['spatial'][first:first + len(indices)], atol=1e-5, rtol=1e-5)
            maximum = max(maximum, float(np.max(np.abs(actual - expected['spatial'][first:first + len(indices)]))))
            local.append(local_features(stages).cpu().numpy())
        path = args.output / ('validation_%04d.npz' % i)
        np.savez_compressed(path, local=np.concatenate(local) if local else np.empty((0, 1568), np.float32))
        new_records.append(dict(file_name=row['file_name'], local_file=path.name, local_sha256=sha(path),
            reference_cache_sha256=record['cache_sha256'], rois=len(row['valid_indices'])))
        count += len(row['valid_indices'])
        if i % 25 == 0:
            print(json.dumps(dict(stage='actual_validation_low_features', image=i, rois=count,
                max_high=maximum, elapsed_s=time.monotonic() - started)), flush=True)
    (args.output / 'validation_index.json').write_text(json.dumps(new_records, indent=2))
    run.update(status='complete', validation_images=len(records), validation_rois=count,
        validation_high_control_max_abs=maximum, validation_index_sha256=sha(args.output / 'validation_index.json'),
        elapsed_s=time.monotonic() - started)
    save()
    (args.output / 'source.py').write_bytes(Path(__file__).read_bytes())
    print(json.dumps(dict(status='complete', training_crops=run['training_crops'], validation_rois=count,
        elapsed_s=run['elapsed_s'])), flush=True)


if __name__ == '__main__':
    main()
