#!/usr/bin/env python3
"""Fit a train-only linear ROI head, then score actual validation proposals.

Feature extraction uses the fixed official backbone on CUDA. Only a small
linear head is fitted on CPU, leaving the current FCOS GPU optimizer alone.
The fitted affine transform is folded into the exportable Conv classifier.
"""
import argparse
import collections
import copy
import hashlib
import json
from pathlib import Path
import time

import cv2
import numpy as np
import torch
from torch.utils.data import DataLoader, Dataset

from native_refiner import build_refiner, crop_tensor
from train_native import Samples, metrics


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


class Objects(Dataset):
    def __init__(self, manifest):
        self.data = Path(manifest['data'])
        self.rows = manifest['records']
        self.contexts = (1.15, 1.4, 1.8)

    def __len__(self):
        return len(self.rows) * len(self.contexts)

    def __getitem__(self, index):
        row = self.rows[index // len(self.contexts)]
        image = cv2.imread(str(self.data / row['file_name']))
        if image is None or image.shape[:2] != (row['height'], row['width']):
            raise ValueError('Missing or changed training image')
        return crop_tensor(image, row['bbox_xyxy'], context=self.contexts[index % len(self.contexts)]), row['target']


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--manifest', type=Path, required=True)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--pretrained', type=Path, required=True)
    parser.add_argument('--pretrained-kind', choices=['official_coco', 'six_class_fcos'], default='official_coco')
    parser.add_argument('--proposals', type=Path, required=True)
    parser.add_argument('--mode', choices=['full', 'tiled'], default='full')
    parser.add_argument('--reuse-features', type=Path)
    parser.add_argument('--reuse-feature-manifest', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if 'test' in args.proposals.name.lower():
        raise ValueError('Prototype selection is validation-only')
    torch.manual_seed(20261108)
    np.random.seed(20261108)
    torch.set_num_threads(4)
    cv2.setNumThreads(1)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    manifest = json.loads(args.manifest.read_bytes())
    if not manifest['training_eligible']:
        raise ValueError('Need finalized train-only object labels')
    data = Path(manifest['data'])
    if sha(data / 'manifest.json') != manifest['data_manifest_sha256']:
        raise ValueError('Training source identity changed')
    for name, digest in manifest['protected_split_sha256'].items():
        if sha(data / name) != digest:
            raise ValueError('Fixed evaluation file changed')
    identities = {row['file_name']: row['sha256'] for row in manifest['records']}
    for name, digest in identities.items():
        if sha(data / name) != digest:
            raise ValueError('Training image identity changed')
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    (output / 'source.py').write_bytes(Path(__file__).read_bytes())
    model = build_refiner(args.source, args.pretrained).cuda().eval()
    features, labels = [], []
    start = time.monotonic()
    objects = Objects(manifest)
    feature_reuse = None
    if bool(args.reuse_features) != bool(args.reuse_feature_manifest):
        raise ValueError('Cached features require their original object manifest')
    if args.reuse_features:
        previous = json.loads((args.reuse_features / 'comparison.json').read_bytes())
        previous_manifest = json.loads(args.reuse_feature_manifest.read_bytes())
        previous_fit = json.loads((args.reuse_features / 'fit.json').read_bytes())
        if sha(args.reuse_feature_manifest) != previous['training_manifest_sha256'] or previous['pretrained_sha256'] != sha(args.pretrained):
            raise ValueError('Cached source/model identity differs')
        source = Path(__file__).with_name('native_refiner.py')
        if previous['source_sha256'][str(source)] != sha(source):
            raise ValueError('Cached feature/crop implementation differs')
        count = len(previous_manifest['records'])
        if manifest['records'][:count] != previous_manifest['records'] or len(manifest['records']) <= count:
            raise ValueError('Expected a strict extension of the cached training objects')
        feature_path = args.reuse_features / 'training_features.npz'
        if sha(feature_path) != previous_fit['feature_npz_sha256'] or previous_fit['contexts'] != list(objects.contexts):
            raise ValueError('Cached feature values or crop contexts changed')
        cached = np.load(feature_path)
        expected_labels = np.repeat([row['target'] for row in previous_manifest['records']], 3)
        if cached['features'].shape != (3 * count, 384) or not np.array_equal(cached['targets'], expected_labels):
            raise ValueError('Cached object ordering/labels differ')
        features.append(torch.from_numpy(cached['features'].copy()))
        labels.append(torch.from_numpy(cached['targets'].copy()))
        feature_reuse = dict(path=str(feature_path.resolve()), sha256=sha(feature_path),
            original_manifest_sha256=sha(args.reuse_feature_manifest), reused_objects=count)
        objects = torch.utils.data.Subset(objects, range(3 * count, len(objects)))
    loader = DataLoader(objects, batch_size=32, shuffle=False, num_workers=2)
    with torch.no_grad():
        for index, (inputs, targets) in enumerate(loader):
            value = model.pool(model.backbone(inputs.cuda())[-1]).flatten(1).cpu()
            if not torch.isfinite(value).all():
                raise ValueError('Non-finite actual CUDA features')
            features.append(value)
            labels.append(targets)
            if index % 25 == 0:
                print(json.dumps(dict(stage='training_features', batch=index, seconds=time.monotonic() - start)), flush=True)
    features, labels = torch.cat(features), torch.cat(labels)
    np.savez_compressed(output / 'training_features.npz', features=features.numpy(), targets=labels.numpy())
    mean = features.mean(0)
    scale = features.std(0, unbiased=False).clamp_min(1e-6)
    normalized = (features - mean) / scale
    head = torch.nn.Linear(features.shape[1], 3)
    with torch.no_grad():
        head.weight.zero_()
        head.bias.zero_()
    class_weights = len(labels) / (3 * torch.bincount(labels).float())
    optimizer = torch.optim.Adam(head.parameters(), lr=.02)
    trace = []
    for step in range(1200):
        optimizer.zero_grad(set_to_none=True)
        logits = head(normalized)
        loss = torch.nn.functional.cross_entropy(logits, labels, weight=class_weights) + .001 * head.weight.square().sum()
        if not torch.isfinite(loss):
            raise ValueError('Non-finite CPU linear fitting loss')
        loss.backward()
        if not all(torch.isfinite(parameter.grad).all() for parameter in head.parameters()):
            raise ValueError('Non-finite CPU head gradient')
        optimizer.step()
        if step % 200 == 0 or step == 1199:
            trace.append(dict(step=step, loss=float(loss.detach()), training_crop_accuracy=float((logits.argmax(1) == labels).float().mean())))
    with torch.no_grad():
        weight = head.weight / scale[None, :]
        bias = head.bias - weight @ mean
        folded = features @ weight.t() + bias
        expected = head(normalized)
        difference = float((folded - expected).abs().max())
        if not torch.allclose(folded, expected, atol=1e-4, rtol=1e-4):
            raise ValueError('Folded affine classifier differs')
        model.classifier.weight.copy_(weight[:, :, None, None].cuda())
        model.classifier.bias.copy_(bias.cuda())
    checkpoint = output / 'fitted.pt'
    torch.save(dict(state_dict=model.state_dict(), classes=manifest['classes'], trained=True,
        initialization=args.pretrained_kind + ' backbone frozen; CPU train-only weighted linear head fitted and folded into Conv.',
        training_manifest_sha256=sha(args.manifest), fit_trace=trace), checkpoint)
    (output / 'fit.json').write_text(json.dumps(dict(features=list(features.shape), contexts=[1.15, 1.4, 1.8],
        feature_npz_sha256=sha(output / 'training_features.npz'), trace=trace,
        folded_max_absolute_difference=difference, fitted_checkpoint_sha256=sha(checkpoint)), indent=2))

    validation_path = data / 'instances_val.json'
    validation = json.loads(validation_path.read_bytes())
    document = json.loads(args.proposals.read_bytes())
    predictions = document[args.mode] if isinstance(document, dict) else document
    if len(predictions) != len(validation['images']):
        raise ValueError('Validation proposals/image count differs')
    reference_path = args.proposals.parent / 'comparison.json'
    reference = json.loads(reference_path.read_bytes())
    reference_digest = reference.get('annotations_sha256')
    if reference_digest != sha(validation_path):
        raise ValueError('Proposal annotation identity is not verified')
    refined = copy.deepcopy(predictions)
    evaluated, invalid = 0, 0
    source_images = []
    with torch.no_grad():
        for index, (row, proposals) in enumerate(zip(validation['images'], refined)):
            path = data / row['file_name']
            image = cv2.imread(str(path))
            if image is None or image.shape[:2] != (row['height'], row['width']):
                raise ValueError('Validation pixels/dimensions unavailable')
            source_images.append(dict(file_name=row['file_name'], sha256=sha(path)))
            pending, crops = [], []
            for proposal in proposals:
                if proposal['class_id'] not in [0, 1]:
                    continue
                x, y, right, bottom = proposal['bbox_original']
                if right <= x or bottom <= y:
                    proposal['confidence'] = 0.
                    invalid += 1
                    continue
                crops.append(crop_tensor(image, [x, y, right, bottom], context=1.4))
                pending.append(proposal)
            for first in range(0, len(crops), 32):
                probabilities = model(torch.stack(crops[first:first + 32]).cuda()).softmax(1).cpu().numpy()
                for proposal, probability in zip(pending[first:first + 32], probabilities):
                    proposal['original_confidence'] = proposal['confidence']
                    proposal['refiner_probabilities'] = probability.tolist()
                    proposal['confidence'] *= float(probability[proposal['class_id']])
                    evaluated += 1
            if index % 25 == 0:
                print(json.dumps(dict(stage='actual_validation_proposals', image=index, classified=evaluated)), flush=True)
    unchanged = all([p for p in before if p['class_id'] not in [0, 1]] ==
                    [p for p in after if p['class_id'] not in [0, 1]]
                    for before, after in zip(predictions, refined))
    if not unchanged:
        raise ValueError('Other four detection classes changed')
    (output / 'predictions.json').write_text(json.dumps(refined))
    report = dict(training_manifest_sha256=sha(args.manifest), pretrained_sha256=sha(args.pretrained),
        pretrained_kind=args.pretrained_kind,
        checkpoint_sha256=sha(checkpoint), proposals_sha256=sha(args.proposals), mode=args.mode,
        annotations_sha256=sha(validation_path), source_images=source_images,
        original=metrics(Samples(data, 'val'), predictions), refined=metrics(Samples(data, 'val'), refined),
        evaluated_proposals=evaluated, invalid_empty_proposals=invalid, other_four_exactly_unchanged=unchanged,
        score_rule='Fixed original confidence * softmax probability for the same focus class, context1.4. No GT filtering, category override, threshold search, new boxes or NMS.',
        fit='Fixed1200-step CPU Adam, LR.02, weighted3class cross entropy + .001 L2 on standardized features. Feature statistics from training only; backbone frozen.',
        elapsed_s=time.monotonic() - start,
        source_sha256={str(path): sha(path) for path in [Path(__file__),
            Path(__file__).with_name('native_refiner.py'), Path(__file__).with_name('train_native.py')]},
        feature_reuse=feature_reuse,
        environment=dict(torch=torch.__version__, opencv=cv2.__version__, numpy=np.__version__,
            cuda=torch.version.cuda, cudnn_allow_tf32=torch.backends.cudnn.allow_tf32,
            matmul_allow_tf32=torch.backends.cuda.matmul.allow_tf32),
        scope='Actual fixed-validation proposal ROI classification experiment, not GT-crop accuracy or final-test results. No HBM, board cascade latency or production activation established.')
    (output / 'comparison.json').write_text(json.dumps(report, indent=2))
    print(json.dumps({key: report[key] for key in ['original', 'refined', 'evaluated_proposals',
        'other_four_exactly_unchanged', 'elapsed_s']}), flush=True)


if __name__ == '__main__':
    main()
