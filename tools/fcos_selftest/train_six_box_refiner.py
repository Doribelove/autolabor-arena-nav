#!/usr/bin/env python3
"""Paired train-only ROI geometry fitting beneath an unchanged six-way head."""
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

from fit_six_class_refiner import unique_objects
from load_six_residual import load_folded_refiner
from native_focus_box import FocusBoxHead, normalized_boxes
from native_spatial_refiner import crop_geometry, encode_box, decode_box, spatial_features
from native_refiner import crop_tensor
from train_native import ROOT, CLASSES

WORK = ROOT / 'runtime/fcos_goal_20261108'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


@torch.no_grad()
def validation_cache(model, rows, data, output):
    records, maximum, count = [], 0., 0
    for i, row in enumerate(rows):
        image_path = data / row['file_name']
        if sha(image_path) != row['image_sha256']:
            raise ValueError('Fixed validation source pixels changed')
        image = cv2.imread(str(image_path))
        features, logits, geometry, encoded = [], [], [], []
        expected = np.load(WORK / 'six_validation_cache' / row['features'])['features']
        for first in range(0, len(row['valid_indices']), 32):
            indices = row['valid_indices'][first:first + 32]
            boxes = [row['proposals'][index]['bbox_original'] for index in indices]
            inputs = torch.stack([crop_tensor(image, box) for box in boxes]).cuda()
            raw = model.backbone(inputs)[-1]
            gap = model.pool(raw).flatten(1)
            error = float(np.max(np.abs(gap.cpu().numpy() - expected[first:first + 32])))
            if error > 1e-6:
                raise ValueError('Actual spatial cache backbone differs from six-class control')
            maximum = max(maximum, error)
            features.append(spatial_features(raw).cpu().numpy())
            logits.append(model.classifier(gap[:, :, None, None]).flatten(1).cpu().numpy())
            for box in boxes:
                value = crop_geometry(box)
                geometry.append(value)
                encoded.append(encode_box(box, value).tolist())
        path = output / ('validation_%04d.npz' % i)
        np.savez_compressed(path, spatial=np.concatenate(features) if features else np.empty((0, 3456), np.float32),
            logits=np.concatenate(logits) if logits else np.empty((0, 6), np.float32),
            encoded=np.asarray(encoded, np.float32).reshape(-1, 4))
        records.append(dict(file_name=row['file_name'], cache_file=path.name, cache_sha256=sha(path),
            geometry=geometry, image_size=[image.shape[1], image.shape[0]]))
        count += len(encoded)
        if i % 25 == 0:
            print(json.dumps(dict(stage='actual_spatial_validation_features', image=i, rois=count,
                max_gap_difference=maximum)), flush=True)
    proof = dict(images=len(records), rois=count, actual_gap_control_max_abs=maximum, records=records)
    (output / 'validation_cache.json').write_text(json.dumps(proof, indent=2))
    return records, proof


@torch.no_grad()
def predictions(head, rows, records, output, local_cache=None):
    head.eval()
    result = []
    for image_index, (row, record) in enumerate(zip(rows, records)):
        saved = np.load(output / record['cache_file'])
        spatial = torch.from_numpy(saved['spatial']).cuda()
        if local_cache:
            local = torch.from_numpy(np.load(local_cache / ('validation_%04d.npz' % image_index))['local']).cuda()
            spatial = torch.cat([spatial, local], dim=1)
        encoded = torch.from_numpy(saved['encoded']).cuda()
        probabilities = torch.from_numpy(saved['logits']).cuda().softmax(1).cpu().numpy()
        delta = []
        for first in range(0, len(spatial), 32):
            delta.extend(head(spatial[first:first + 32], encoded[first:first + 32]).cpu().numpy().tolist())
        updated = copy.deepcopy(row['proposals'])
        valid = set(row['valid_indices'])
        for i, value in enumerate(updated):
            if i not in valid:
                value['confidence'] = 0.
        for ordinal, (index, probability, correction) in enumerate(zip(row['valid_indices'], probabilities, delta)):
            value = updated[index]
            category = int(probability.argmax())
            value.update(class_id=category, class_name=CLASSES[category], is_trash=category != 5,
                confidence=float(value['confidence'] * probability[category]))
            if category in [0, 1] and np.any(correction):
                adjusted = saved['encoded'][ordinal].astype(np.float64) + np.asarray(correction)
                value['bbox_original'] = decode_box(adjusted, record['geometry'][ordinal], *record['image_size'])
        result.append(unique_objects(updated))
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--steps', type=int, default=1200)
    parser.add_argument('--reuse-validation-cache', action='store_true')
    parser.add_argument('--reference-validation-cache', type=Path)
    parser.add_argument('--local-cache', type=Path, help='Paired high-only vs high+stride4 features, both SmoothL1')
    args = parser.parse_args()
    torch.manual_seed(20261108)
    torch.set_num_threads(4)
    cv2.setNumThreads(1)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    if args.local_cache:
        # This optional experiment depends on the specific real CUDA cache
        # producer, never a lock or old status file alone.
        while True:
            state = subprocess.run(['systemctl', '--user', 'show', 'autolabor-fcos-roi-local-cache.service',
                '-p', 'ActiveState', '-p', 'MainPID'], capture_output=True, text=True, check=True)
            current = dict(line.split('=', 1) for line in state.stdout.splitlines() if '=' in line)
            if current['ActiveState'] not in ['active', 'activating', 'deactivating']:
                break
            if int(current['MainPID']) == 0 or not (Path('/proc') / current['MainPID']).exists():
                raise ValueError('Cache producer active without a live process')
            time.sleep(15)
    args.output.mkdir(parents=True, exist_ok=args.reuse_validation_cache)
    started = time.monotonic()
    data = WORK / 'data_v17_eyad_identity'
    source = WORK / 'spatial_roi_refiner'
    manifest_path = WORK / 'spatial_roi_regions/manifest.json'
    manifest = json.loads(manifest_path.read_bytes())
    old = json.loads((source / 'comparison.json').read_bytes())
    if not manifest['training_eligible'] or old['training_manifest_sha256'] != sha(manifest_path):
        raise ValueError('Original actual train-only spatial feature provenance changed')
    train_data = Path(manifest['data'])
    if sha(train_data / 'manifest.json') != manifest['data_manifest_sha256']:
        raise ValueError('Geometry training data changed')
    for name, digest in manifest['protected_split_sha256'].items():
        if sha(data / name) != digest or sha(train_data / name) != digest:
            raise ValueError('Protected evaluation split changed')
    old_model = torch.load(str(source / 'spatial_model/fitted.pt'), map_location='cpu')
    for name, digest in old_model['source_sha256'].items():
        if sha(name) != digest:
            raise ValueError('Actual frozen feature producing source changed')
    model_path = WORK / 'ptq_six_residual/export/full_float_model.pt'
    model, _ = load_folded_refiner(model_path)
    model = model.cuda().eval()
    if old['pretrained_sha256'] != sha(WORK / 'train_v4_legacy_crops/best.pt'):
        raise ValueError('Expected shared immutable v4 backbone')
    cache = np.load(source / 'training_features.npz')
    entries = json.loads((source / 'training_crop_geometry.json').read_bytes())
    active = np.flatnonzero(cache['regression_mask'])
    spatial = torch.from_numpy(cache['spatial'][active].copy()).cuda()
    expected = torch.from_numpy(cache['box_targets'][active].copy()).cuda()
    labels = torch.from_numpy(cache['labels'][active].copy()).cuda()
    encoded = []
    for index in active:
        entry = entries[index]
        encoded.append(encode_box(entry['proposal'], entry['geometry']))
    encoded = torch.from_numpy(np.asarray(encoded)).cuda()
    # Recompute source pixels/features for both classes, plus a jittered view.
    checks = []
    choices = sorted(set([0, 1, len(active) // 2, len(active) - 1,
        next(i for i, value in enumerate(labels.tolist()) if value == 1)]))
    with torch.no_grad():
        for local in choices:
            entry = entries[active[local]]
            row = manifest['records'][entry['record_index']]
            path = train_data / row['file_name']
            if sha(path) != row['sha256']:
                raise ValueError('Retained geometry training source pixels changed')
            image = cv2.imread(str(path))
            actual = spatial_features(model.backbone(crop_tensor(image, entry['proposal'],
                context=entry['context'])[None].cuda())[-1])[0]
            error = float((actual - spatial[local]).abs().max())
            torch.testing.assert_close(actual, spatial[local], atol=1e-5, rtol=1e-5)
            checks.append(dict(training_index=int(active[local]), source=row['file_name'], max_feature_difference=error))
    rows = [json.loads(line) for line in (WORK / 'six_validation_cache/index.jsonl').read_text().splitlines()]
    validation_root = args.reference_validation_cache or args.output
    if args.reuse_validation_cache or args.reference_validation_cache:
        cache_proof = json.loads((validation_root / 'validation_cache.json').read_bytes())
        records = cache_proof['records']
        if len(records) != len(rows) or cache_proof['actual_gap_control_max_abs'] > 1e-6:
            raise ValueError('Expected complete actual validation spatial features')
        with torch.no_grad():
            for record, row in zip(records, rows):
                path = validation_root / record['cache_file']
                if (record['file_name'] != row['file_name'] or sha(path) != record['cache_sha256']
                        or sha(data / row['file_name']) != row['image_sha256']):
                    raise ValueError('Actual spatial feature/source identity changed')
                cached_logits = np.load(path)['logits']
                gap = torch.from_numpy(np.load(WORK / 'six_validation_cache' / row['features'])['features']).cuda()
                for first in range(0, len(gap), 32):
                    actual = model.classifier(gap[first:first + 32, :, None, None]).flatten(1).cpu().numpy()
                    np.testing.assert_allclose(actual, cached_logits[first:first + 32], atol=1e-5, rtol=1e-5)
    else:
        records, cache_proof = validation_cache(model, rows, data, args.output)
    head = FocusBoxHead(spatial.mean(0), spatial.std(0, unbiased=False).clamp_min(.001)).cuda()
    heads = dict(smooth_l1=head, giou=copy.deepcopy(head))
    features_by_head = {name: spatial for name in heads}
    local_proof = None
    if args.local_cache:
        local_proof = json.loads((args.local_cache / 'manifest.json').read_bytes())
        if (local_proof['status'] != 'complete' or local_proof['model_checkpoint_sha256'] != sha(model_path)
                or local_proof['reference_validation_cache_sha256'] != sha(validation_root / 'validation_cache.json')
                or local_proof['original_training_features_sha256'] != sha(source / 'training_features.npz')
                or local_proof['validation_index_sha256'] != sha(args.local_cache / 'validation_index.json')
                or local_proof['training_local_sha256'] != sha(args.local_cache / 'training_local.npz')):
            raise ValueError('Completed actual local-feature cache/provenance required')
        for name, digest in local_proof['protected_split_sha256'].items():
            if sha(data / name) != digest:
                raise ValueError('Local feature protected evaluation identity changed')
        indices = json.loads((args.local_cache / 'validation_index.json').read_bytes())
        if len(indices) != len(records):
            raise ValueError('Incomplete local validation cache')
        for cached, record in zip(indices, records):
            if (cached['file_name'] != record['file_name']
                    or cached['reference_cache_sha256'] != record['cache_sha256']
                    or sha(args.local_cache / cached['local_file']) != cached['local_sha256']):
                raise ValueError('Local validation feature/reference changed')
        saved = np.load(args.local_cache / 'training_local.npz')
        np.testing.assert_array_equal(saved['original_indices'], active)
        local = torch.from_numpy(saved['local']).cuda()
        combined = torch.cat([spatial, local], dim=1)
        augmented = FocusBoxHead(combined.mean(0), combined.std(0, unbiased=False).clamp_min(.001)).cuda()
        with torch.no_grad():
            augmented.hidden.weight.zero_()
            augmented.hidden.weight[:, :3456].copy_(head.hidden.weight[:, :3456])
            augmented.hidden.weight[:, -4:].copy_(head.hidden.weight[:, -4:])
            augmented.hidden.bias.copy_(head.hidden.bias)
            augmented.delta.load_state_dict(head.delta.state_dict())
            a = torch.cat([(spatial[:64] - head.mean) / head.scale, encoded[:64]], dim=1)
            b = torch.cat([(combined[:64] - augmented.mean) / augmented.scale, encoded[:64]], dim=1)
            torch.testing.assert_close(head.hidden(a[:, :, None, None]),
                augmented.hidden(b[:, :, None, None]), atol=1e-5, rtol=1e-5)
        heads = dict(high_only=head, high_and_local=augmented)
        features_by_head = dict(high_only=spatial, high_and_local=combined)
    controls = predictions(head, rows, records, validation_root)
    reference = json.loads((WORK / 'six_residual_board_inputs/float_predictions.json').read_bytes())
    maximum = 0.
    key = lambda row: (row['class_id'], *row['bbox_original'])
    for actual, expected_rows in zip(controls, reference):
        aa, bb = sorted(actual, key=key), sorted(expected_rows, key=key)
        if len(aa) != len(bb) or [a['class_id'] for a in aa] != [b['class_id'] for b in bb]:
            raise ValueError('Zero delta six-class baseline count/class differs')
        for a, b in zip(aa, bb):
            np.testing.assert_allclose(a['bbox_original'], b['bbox_original'], atol=.001, rtol=1e-6)
            error = abs(a['confidence'] - b['confidence'])
            if error > 1e-6:
                raise ValueError('Zero delta six-class baseline score differs')
            maximum = max(maximum, error)
    from heal.models.losses.giou_loss import GIoULoss
    giou = GIoULoss(loss_name='box_giou', loss_weight=1.)
    optimizers = {name: torch.optim.AdamW(value.parameters(), lr=.0003, weight_decay=.001)
        for name, value in heads.items()}
    weights = torch.bincount(labels).float().reciprocal()[labels]
    generator = torch.Generator(device='cuda').manual_seed(20261108)
    run = dict(status='training', source_sha256={str(path.resolve()): sha(path) for path in [Path(__file__),
        Path(__file__).with_name('native_focus_box.py')]}, training_crops=len(active), steps=args.steps,
        completed_steps=0, training_manifest_sha256=sha(manifest_path),
        frozen_training_feature_sha256=sha(source / 'training_features.npz'),
        classifier_checkpoint_sha256=sha(model_path), six_class_zero_delta_max_score_difference=maximum,
        training_cuda_checks=checks, actual_validation_cache=cache_proof, actual_local_cache=local_proof,
        rule='Paired zero-initialized residual MLP64, identical draws; original integer ROI geometry supplied explicitly. Six-way classification frozen. Only predicted cigarette/paper boxes refined. GIoU vs SmoothL1, final tests sealed.',
        scope='Actual private CUDA ROI geometry experiment. No production activation, live camera, ROS, vehicle motion or BPU performance claim.')
    save = lambda: (args.output / 'run.json').write_text(json.dumps(run, indent=2))
    save()
    del model
    torch.cuda.empty_cache()
    retention = json.loads((ROOT / 'config/fcos_optimization_goal.json').read_bytes())['current_baseline']['validation_ap50']
    baseline = json.loads((WORK / 'six_residual_board_inputs/float_coco.json').read_bytes())['per_class']
    if args.local_cache:
        baseline = json.loads((validation_root / 'smooth_l1_0300_coco.json').read_bytes())['per_class']
        run['rule'] = 'Paired high-only vs high+stride4 native ROI features. Both SmoothL1, identical first hidden activations/zero delta/positive draw sequence. Six-way classifier frozen. Compare against previous selected geometry control; final tests sealed.'
        save()
    best = (min(baseline[name]['coco_ap50'] for name in ['cigarette', 'paper']),
        sum(baseline[name]['coco_ap50'] for name in ['cigarette', 'paper']) / 2)
    for step in range(args.steps):
        draw = torch.multinomial(weights, 256, replacement=True, generator=generator)
        trace = {}
        for name, value in heads.items():
            value.train()
            optimizers[name].zero_grad(set_to_none=True)
            actual = encoded[draw] + value(features_by_head[name][draw], encoded[draw])
            if name == 'giou':
                loss = giou(normalized_boxes(actual), normalized_boxes(expected[draw]))['box_giou']
            else:
                loss = torch.nn.functional.smooth_l1_loss(actual, expected[draw])
            if not torch.isfinite(loss):
                raise ValueError('Nonfinite actual residual geometry loss')
            loss.backward()
            norm = torch.nn.utils.clip_grad_norm_(value.parameters(), 10.)
            if not torch.isfinite(norm):
                raise ValueError('Nonfinite actual residual geometry gradient')
            optimizers[name].step()
            trace[name] = dict(loss=float(loss.detach()), gradient_norm=float(norm))
        if step % 100 == 0:
            print(json.dumps(dict(stage='geometry_fit', step=step + 1, losses=trace,
                elapsed_s=time.monotonic() - started)), flush=True)
        if (step + 1) % 300 == 0 or step + 1 == args.steps:
            for name, value in heads.items():
                prefix = '%s_%04d' % (name, step + 1)
                result = predictions(value, rows, records, validation_root,
                    args.local_cache if name == 'high_and_local' else None)
                path = args.output / (prefix + '_predictions.json')
                path.write_text(json.dumps(result))
                report_path = args.output / (prefix + '_coco.json')
                with (args.output / (prefix + '_coco.log')).open('w') as log:
                    subprocess.run([sys.executable, str(Path(__file__).with_name('audit_operating_points.py')),
                        '--annotations', str(data / 'instances_val.json'), '--predictions', str(path),
                        '--output', str(report_path)], check=True, stdout=log, stderr=subprocess.STDOUT)
                report = json.loads(report_path.read_bytes())['per_class']
                focus = {n: report[n]['coco_ap50'] for n in ['cigarette', 'paper']}
                score = min(focus.values()), sum(focus.values()) / 2
                eligible = all(focus[n] >= baseline[n]['coco_ap50'] for n in focus) and all(
                    report[n]['coco_ap50'] >= retention[n] - .03 for n in ['leaf', 'stone', 'bottle', 'person'])
                accepted = eligible and score > best
                if accepted:
                    best = score
                    torch.save(dict(state_dict={key: v.detach().cpu() for key, v in value.state_dict().items()},
                        model_kind='six_class_focus_residual_box_head', width=64, step=step + 1,
                        feature_channels=features_by_head[name].shape[1],
                        criterion=name, run=run, report_sha256=sha(report_path)), args.output / 'best.pt')
                run.update(completed_steps=step + 1, last_evaluation=dict(criterion=name, focus_ap50=focus,
                    eligible=eligible, selected=accepted))
                save()
                print(json.dumps(dict(stage='geometry_validation', step=step + 1, criterion=name,
                    focus_ap50=focus, eligible=eligible, selected=accepted)), flush=True)
    run.update(status='complete', completed_steps=args.steps, elapsed_s=time.monotonic() - started,
        candidate_selected=(args.output / 'best.pt').exists())
    save()
    print(json.dumps(dict(status='complete', elapsed_s=run['elapsed_s'], candidate_selected=run['candidate_selected'])), flush=True)


if __name__ == '__main__':
    main()
