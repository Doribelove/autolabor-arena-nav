#!/usr/bin/env python3
"""Paired six-class nonlinear correction with/without uniform outlier exposure."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
import torch

from fit_six_class_refiner import SixObjects, unique_objects
from fit_six_objectness import key
from native_six_residual import SixResidualHead
from train_native import ROOT, CLASSES

WORK = ROOT / 'runtime/fcos_goal_20261108'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


@torch.no_grad()
def evaluate(head, rows, cache):
    head.eval()
    result = []
    for row in rows:
        features = torch.from_numpy(np.load(cache / row['features'])['features']).cuda()
        probabilities = []
        for first in range(0, len(features), 32):
            output = head(features[first:first + 32]).flatten(1)
            if not torch.isfinite(output).all():
                raise ValueError('Nonfinite actual six-logit residual outputs')
            probabilities.extend(output.softmax(1).cpu().tolist())
        updated = copy.deepcopy(row['proposals'])
        valid = set(row['valid_indices'])
        for i, value in enumerate(updated):
            if i not in valid:
                value['confidence'] = 0.
        for index, probability in zip(row['valid_indices'], probabilities):
            value = updated[index]
            category = int(np.argmax(probability))
            value.update(detector_class_id=value['class_id'], detector_confidence=value['confidence'],
                class_id=category, class_name=CLASSES[category], is_trash=category != 5,
                six_class_probabilities=probability,
                confidence=float(value['confidence'] * probability[category]))
        result.append(unique_objects(updated))
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--cache', type=Path, required=True)
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--steps', type=int, default=1200)
    args = parser.parse_args()
    torch.manual_seed(20261108)
    torch.set_num_threads(4)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    # The feature producer is checked through actual service state, rather than
    # assuming an existing manifest means a still-running job has completed.
    while True:
        result = subprocess.run(['systemctl', '--user', 'show', 'autolabor-fcos-six-validation-cache.service',
            '-p', 'ActiveState', '--value'], capture_output=True, text=True, check=True)
        if result.stdout.strip() not in ['active', 'activating', 'deactivating']:
            break
        time.sleep(15)
    cache_meta = json.loads((args.cache / 'manifest.json').read_bytes())
    if (cache_meta['status'] != 'complete' or cache_meta['data_manifest_sha256'] != sha(args.data / 'manifest.json')
            or cache_meta['index_sha256'] != sha(args.cache / 'index.jsonl')
            or cache_meta['original_predictions_max_absolute_difference'] > 1e-6):
        raise ValueError('Completed actual fixed-validation feature/control proof required')
    clean_path = WORK / 'clean_six_class_export/fitted_six_class.pt'
    clean = torch.load(str(clean_path), map_location='cpu')
    if sha(clean_path) != cache_meta['checkpoint_sha256']:
        raise ValueError('Six-way anchor differs from actual validation control')
    training_proof = json.loads((WORK / 'six_objectness/comparison.json').read_bytes())
    if training_proof['data_manifest_sha256'] != cache_meta['data_manifest_sha256']:
        raise ValueError('Clean source training identity differs')
    old_data = WORK / 'data_v16_eyad_ground'
    old_fit = WORK / 'six_class_refiner'
    old_manifest = json.loads((old_fit / 'comparison.json').read_bytes())
    if old_manifest['training_data_sha256'] != sha(old_data / 'manifest.json'):
        raise ValueError('Frozen pre-filter feature source changed')
    feature_path = old_fit / 'training_features.npz'
    if sha(feature_path) != training_proof['retained_cache_sha256']:
        raise ValueError('Actual frozen positive feature values changed')
    objects, previous = SixObjects(args.data), SixObjects(old_data)
    lookup = {key(row): i for i, row in enumerate(previous.rows)}
    indices = [lookup[key(row)] * 3 + context for row in objects.rows for context in range(3)]
    saved_features = np.load(feature_path)
    positive = torch.from_numpy(saved_features['features'][indices].copy()).cuda()
    targets = torch.tensor([row['target'] for row in objects.rows for _ in range(3)], device='cuda')
    if not np.array_equal(saved_features['targets'][indices], targets.cpu().numpy()):
        raise ValueError('Training feature target identity differs')
    negative_manifest_path = WORK / 'refiner_objects_confusers/manifest.json'
    negative_manifest = json.loads(negative_manifest_path.read_bytes())
    negative_lookup = {json.dumps(row, sort_keys=True): i for i, row in enumerate(negative_manifest['records'])}
    negative_indices = [negative_lookup[json.dumps(row, sort_keys=True)] * 3 + context
        for row in training_proof['negative_records'] for context in range(3)]
    negative_path = WORK / 'refiner_linear_v4_backbone/training_features.npz'
    if sha(negative_path) != training_proof['negative_cache_sha256']:
        raise ValueError('Verified known-nontarget feature values changed')
    negative = torch.from_numpy(np.load(negative_path)['features'][negative_indices].copy()).cuda()
    for name, digest in cache_meta['protected_split_sha256'].items():
        if sha(args.data / name) != digest:
            raise ValueError('Protected evaluation annotation changed')
    rows = [json.loads(line) for line in (args.cache / 'index.jsonl').read_text().splitlines()]
    for row in rows:
        if sha(args.cache / row['features']) != row['feature_sha256']:
            raise ValueError('Actual validation embedding changed')
    head = SixResidualHead(clean['state_dict']['classifier.weight'], clean['state_dict']['classifier.bias'],
        positive.mean(0).cpu(), positive.std(0, unbiased=False).clamp_min(1e-6).cpu()).cuda()
    heads = {'positive_ce': head, 'uniform_outlier': copy.deepcopy(head)}
    initial = {name: value.detach().cpu().clone() for name, value in head.state_dict().items()}
    if not all(torch.equal(value.detach().cpu(), initial[name]) for name, value in heads['uniform_outlier'].state_dict().items()):
        raise ValueError('Paired residual initial states differ')
    with torch.no_grad():
        logits = head(positive[:32]).flatten(1)
        anchor = torch.nn.functional.linear(positive[:32], clean['state_dict']['classifier.weight'][:, :, 0, 0].cuda(), clean['state_dict']['classifier.bias'].cuda())
        torch.testing.assert_close(logits, anchor, atol=1e-5, rtol=1e-5)
    args.output.mkdir(parents=True, exist_ok=False)
    sources = [Path(__file__), Path(__file__).with_name('native_six_residual.py')]
    for path in sources:
        (args.output / path.name).write_bytes(path.read_bytes())
    run = dict(status='training', steps=args.steps, completed_steps=0, source_sha256={str(path.resolve()): sha(path) for path in sources},
        data_manifest_sha256=cache_meta['data_manifest_sha256'], cache_manifest_sha256=sha(args.cache / 'manifest.json'),
        anchor_checkpoint_sha256=sha(clean_path), training_crops=len(positive), negative_crops=len(negative),
        paired_initialization_exact=True, best_step=0, best_mode='linear_reference',
        rule='Frozen six-class linear anchor plus trainable96wide Conv/ReLU/Conv residual. Balanced six-class CE, paired with optional .5 uniform-target CE on verified known nontargets. Both branches use the same positive/negative draw sequence; six output labels remain exclusive.',
        method_reference='https://arxiv.org/abs/1812.04606',
        scope='Private actual CUDA head training with fixed frozen backbone features; fixed val only, final tests sealed. No old revoked fitted weights, production activation or vehicle operation.')
    def save():
        (args.output / 'run.json').write_text(json.dumps(run, indent=2))
    save()
    optimizers = {name: torch.optim.AdamW([p for p in model.parameters() if p.requires_grad], lr=.001, weight_decay=.0001) for name, model in heads.items()}
    schedulers = {name: torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, T_max=args.steps, eta_min=.00001) for name, optimizer in optimizers.items()}
    weights = torch.bincount(targets).float().reciprocal()[targets]
    generator = torch.Generator(device='cuda').manual_seed(20261108)
    baseline = json.loads((WORK / 'six_objectness/six_class_only_coco.json').read_bytes())['per_class']
    retention = json.loads((ROOT / 'config/fcos_optimization_goal.json').read_bytes())['current_baseline']['validation_ap50']
    best = (min(baseline[name]['coco_ap50'] for name in ['cigarette', 'paper']),
        sum(baseline[name]['coco_ap50'] for name in ['cigarette', 'paper']) / 2)
    started = time.monotonic()
    for step in range(args.steps):
        draw = torch.multinomial(weights, 256, replacement=True, generator=generator)
        negative_draw = torch.randint(len(negative), (128,), device='cuda', generator=generator)
        batch_trace = {}
        for name, model in heads.items():
            model.train()
            optimizer = optimizers[name]
            optimizer.zero_grad(set_to_none=True)
            output = model(positive[draw]).flatten(1)
            ce = torch.nn.functional.cross_entropy(output, targets[draw])
            uniform = ce * 0.
            if name == 'uniform_outlier':
                outside = model(negative[negative_draw]).flatten(1)
                uniform = -.5 * outside.log_softmax(1).mean()
            loss = ce + uniform
            if not torch.isfinite(loss):
                raise ValueError('Nonfinite actual six-way residual loss')
            loss.backward()
            norm = torch.nn.utils.clip_grad_norm_([p for p in model.parameters() if p.requires_grad], 10.)
            if not torch.isfinite(norm):
                raise ValueError('Nonfinite actual residual gradient')
            optimizer.step()
            schedulers[name].step()
            batch_trace[name] = dict(positive_ce=float(ce.detach()), uniform_ce=float(uniform.detach()), gradient_norm=float(norm))
        if step % 100 == 0:
            print(json.dumps(dict(step=step + 1, losses=batch_trace, elapsed_s=time.monotonic() - started)), flush=True)
        if (step + 1) % 300 == 0 or step + 1 == args.steps:
            for name, model in heads.items():
                prefix = '%s_%04d' % (name, step + 1)
                values = evaluate(model, rows, args.cache)
                prediction = args.output / (prefix + '_predictions.json')
                prediction.write_text(json.dumps(values))
                report_path = args.output / (prefix + '_coco.json')
                with (args.output / (prefix + '_coco.log')).open('w') as log:
                    subprocess.run([sys.executable, str(Path(__file__).with_name('audit_operating_points.py')),
                        '--annotations', str(args.data / 'instances_val.json'), '--predictions', str(prediction),
                        '--output', str(report_path)], check=True, stdout=log, stderr=subprocess.STDOUT)
                report = json.loads(report_path.read_bytes())['per_class']
                focus = {n: report[n]['coco_ap50'] for n in ['cigarette', 'paper']}
                score = min(focus.values()), sum(focus.values()) / 2
                eligible = (all(focus[n] >= baseline[n]['coco_ap50'] for n in focus)
                    and all(report[n]['coco_ap50'] >= retention[n] - .03 for n in CLASSES[2:]))
                checkpoint = dict(state_dict={key: value.detach().cpu().clone() for key, value in model.state_dict().items()},
                    model_kind='six_residual_mlp', trained=True, width=96, classes=CLASSES, step=step + 1,
                    training_mode=name, run=copy.deepcopy(run), validation=report,
                    data_manifest_sha256=run['data_manifest_sha256'], anchor_checkpoint_sha256=sha(clean_path))
                torch.save(checkpoint, args.output / (prefix + '.pt'))
                if eligible and score > best:
                    best = score
                    run.update(best_step=step + 1, best_mode=name, best_focus_ap50=focus)
                    torch.save(checkpoint, args.output / 'best.pt')
                print(json.dumps(dict(step=step + 1, mode=name, focus_ap50=focus, eligible=eligible)), flush=True)
            run.update(completed_steps=step + 1, elapsed_s=time.monotonic() - started)
            save()
    run.update(status='training_complete', completed_steps=args.steps, elapsed_s=time.monotonic() - started)
    save()


if __name__ == '__main__':
    main()
