#!/usr/bin/env python3
"""Six exclusive classes with a focus expert and conditional nonfocus expert."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import subprocess
import sys

import numpy as np
import torch

from fit_six_class_refiner import unique_objects
from native_six_residual import SixResidualHead
from train_native import ROOT, CLASSES

WORK = ROOT / 'runtime/fcos_goal_20261108'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--cache', type=Path, required=True)
    parser.add_argument('--residual', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    torch.set_num_threads(4)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    cache = json.loads((args.cache / 'manifest.json').read_bytes())
    if cache['status'] != 'complete' or cache['index_sha256'] != sha(args.cache / 'index.jsonl'):
        raise ValueError('Verified full-validation cache required')
    clean_path = WORK / 'clean_six_class_export/fitted_six_class.pt'
    if sha(clean_path) != cache['checkpoint_sha256']:
        raise ValueError('Six-class anchor changed')
    clean = torch.load(str(clean_path), map_location='cpu')
    residual = torch.load(str(args.residual), map_location='cpu')
    if residual['model_kind'] != 'six_residual_mlp' or residual['anchor_checkpoint_sha256'] != sha(clean_path):
        raise ValueError('Actual residual head/anchor identity differs')
    learned = SixResidualHead(clean['state_dict']['classifier.weight'], clean['state_dict']['classifier.bias'],
        torch.zeros(384), torch.ones(384), width=residual['width']).cuda().eval()
    learned.load_state_dict(residual['state_dict'], strict=True)
    linear = torch.nn.Conv2d(384, 6, 1).cuda().eval()
    linear.weight.data.copy_(clean['state_dict']['classifier.weight'])
    linear.bias.data.copy_(clean['state_dict']['classifier.bias'])
    focus_path = WORK / 'refiner_realwaste_on1280/fitted.pt'
    focus_state = torch.load(str(focus_path), map_location='cpu')
    for name, value in focus_state['state_dict'].items():
        if name.startswith('backbone.') and not torch.equal(value.cpu(), clean['state_dict'][name].cpu()):
            raise ValueError('Experts must share the same actual frozen backbone')
    focus = torch.nn.Conv2d(384, 3, 1).cuda().eval()
    focus.weight.data.copy_(focus_state['state_dict']['classifier.weight'])
    focus.bias.data.copy_(focus_state['state_dict']['classifier.bias'])
    args.output.mkdir(parents=True, exist_ok=False)
    rows = [json.loads(line) for line in (args.cache / 'index.jsonl').read_text().splitlines()]
    predictions = {'gated_linear': [], 'gated_residual': []}
    with torch.no_grad():
        for index, row in enumerate(rows):
            if sha(args.cache / row['features']) != row['feature_sha256']:
                raise ValueError('Actual source embedding changed')
            values = torch.from_numpy(np.load(args.cache / row['features'])['features']).cuda()
            focus_probability, six_probabilities = [], {'gated_linear': [], 'gated_residual': []}
            for first in range(0, len(values), 32):
                features = values[first:first + 32, :, None, None]
                focus_probability.extend(focus(features).flatten(1).softmax(1).cpu().tolist())
                six_probabilities['gated_linear'].extend(linear(features).flatten(1).softmax(1).cpu().tolist())
                six_probabilities['gated_residual'].extend(learned(features).flatten(1).softmax(1).cpu().tolist())
            for mode in predictions:
                updated = copy.deepcopy(row['proposals'])
                valid = set(row['valid_indices'])
                for i, prediction in enumerate(updated):
                    if i not in valid:
                        prediction['confidence'] = 0.
                for i, f, s in zip(row['valid_indices'], focus_probability, six_probabilities[mode]):
                    # Preserve the calibrated cigarette/paper expert scores;
                    # the other four categories additionally require six-way
                    # evidence. The total agreement mass may be less than1.
                    q = np.array([f[0], f[1], *[f[2] * p for p in s[2:]]], dtype=float)
                    mass = float(q.sum())
                    probability = q / max(mass, 1e-12)
                    category = int(q.argmax())
                    value = updated[i]
                    value.update(detector_class_id=value['class_id'], detector_confidence=value['confidence'],
                        class_id=category, class_name=CLASSES[category], is_trash=category != 5,
                        six_class_probabilities=probability.tolist(), expert_agreement_mass=mass,
                        confidence=float(value['confidence'] * q[category]))
                predictions[mode].append(unique_objects(updated))
            if index % 40 == 0:
                print(json.dumps(dict(image=index, complete=True)), flush=True)
    data = Path(cache['data'])
    reports = {}
    for mode, values in predictions.items():
        path = args.output / (mode + '_predictions.json')
        path.write_text(json.dumps(values))
        report = args.output / (mode + '_coco.json')
        with (args.output / (mode + '_coco.log')).open('w') as log:
            subprocess.run([sys.executable, str(Path(__file__).with_name('audit_operating_points.py')),
                '--annotations', str(data / 'instances_val.json'), '--predictions', str(path),
                '--output', str(report)], check=True, stdout=log, stderr=subprocess.STDOUT)
        reports[mode] = json.loads(report.read_bytes())
    result = dict(status='complete', classes=CLASSES, focus_checkpoint_sha256=sha(focus_path),
        linear_checkpoint_sha256=sha(clean_path), residual_checkpoint_sha256=sha(args.residual),
        cache_manifest_sha256=sha(args.cache / 'manifest.json'), validation=reports,
        rule='q0=f0,q1=f1,q2..5=f2*s2..5. Six probabilities=q/sum(q), category=argmax(q), confidence=detector_score*max(q). Same-class/overlapping objects use class-agnosticIoU.6NMS.',
        source_sha256=sha(__file__),
        scope='Actual CUDA expert heads on exact frozen features, fixed166val COCO; two learned heads share the same backbone. No final-test, BPU profiling or production selection.')
    (args.output / 'comparison.json').write_text(json.dumps(result, indent=2))
    (args.output / 'source.py').write_bytes(Path(__file__).read_bytes())
    print(json.dumps({mode: {name: value['per_class'][name]['coco_ap50'] for name in CLASSES} for mode, value in reports.items()}), flush=True)


if __name__ == '__main__':
    main()
