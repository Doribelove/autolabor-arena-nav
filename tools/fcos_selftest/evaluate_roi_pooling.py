#!/usr/bin/env python3
"""Train-only fixed-backbone pooling ablation, actual fixed-val proposals.

All four heads share training crops, backbone, optimizer and zero initialization.
Each center window is a constant slice+pool deployable with the learned BPU head.
"""
import argparse
import collections
import copy
import hashlib
import json
import os
from pathlib import Path
import time

import cv2
import numpy as np
import torch
from torch.utils.data import DataLoader

from fit_refiner_linear import Objects
from native_refiner import build_refiner, crop_tensor
from native_refiner_pool import pooled_features, PoolRefiner
from train_native import Samples, metrics


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--manifest', type=Path, required=True)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--pretrained', type=Path, required=True)
    parser.add_argument('--proposals', type=Path, required=True)
    parser.add_argument('--global-reference', type=Path, required=True)
    parser.add_argument('--reuse-cache', type=Path, help='Resume completed actual embeddings after a later control/reporting failure')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    torch.manual_seed(20261108)
    torch.set_num_threads(4)
    cv2.setNumThreads(1)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    manifest = json.loads(args.manifest.read_bytes())
    data = Path(manifest['data'])
    if not manifest['training_eligible'] or sha(data / 'manifest.json') != manifest['data_manifest_sha256']:
        raise ValueError('Expected finalized training regions')
    for name, digest in manifest['protected_split_sha256'].items():
        if sha(data / name) != digest:
            raise ValueError('Fixed evaluation identity changed')
    for name, digest in {row['file_name']: row['sha256'] for row in manifest['records']}.items():
        if sha(data / name) != digest:
            raise ValueError('Training source image changed')
    reference = json.loads((args.proposals.parent / 'comparison.json').read_bytes())
    validation = json.loads((data / 'instances_val.json').read_bytes())
    if reference['annotations_sha256'] != sha(data / 'instances_val.json'):
        raise ValueError('Expected the fixed validation proposal set')
    trace = {row['file_name']: row['image_sha256'] for row in reference['trace']}
    predictions = json.loads(args.proposals.read_bytes())['full']
    if len(predictions) != len(validation['images']):
        raise ValueError('Incomplete fixed-val proposals')
    previous = json.loads((args.global_reference / 'comparison.json').read_bytes())
    if previous['training_manifest_sha256'] != sha(args.manifest) or previous['pretrained_sha256'] != sha(args.pretrained) or previous['proposals_sha256'] != sha(args.proposals):
        raise ValueError('GAP control source weights/data/proposals differ')
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    (output / 'source.py').write_bytes(Path(__file__).read_bytes())
    model = build_refiner(args.source, args.pretrained).cuda().eval()
    widths = [1, 3, 5, 7]
    objects = Objects(manifest)
    training = {width: [] for width in widths}
    targets = []
    start = time.monotonic()
    cached_validation=None
    cache_proof=None
    if args.reuse_cache:
        origin=json.loads((args.reuse_cache/'cache_origin.json').read_bytes())
        for key,path in [('training_manifest',args.manifest),('pretrained',args.pretrained),('proposals',args.proposals)]:
            if sha(path)!=origin['sha256'][key]:raise ValueError('Cached embedding input differs: '+key)
        for key in ['source','training_features','validation_features']:
            if sha(origin['paths'][key])!=origin['sha256'][key]:raise ValueError('Cached extraction artifact changed: '+key)
        train_cache=np.load(origin['paths']['training_features']);cached_validation=np.load(origin['paths']['validation_features'])
        training={width:torch.from_numpy(train_cache['center%d'%width].copy())for width in widths}
        targets=torch.from_numpy(train_cache['targets'].copy())
        np.testing.assert_array_equal(targets.numpy(),np.repeat([row['target']for row in manifest['records']],3))
        if any(value.shape!=(len(objects),384)or not torch.isfinite(value).all()for value in training.values()):
            raise ValueError('Incomplete/nonfinite cached training embeddings')
        cache_proof=dict(origin_sha256=sha(args.reuse_cache/'cache_origin.json'),artifacts=origin['sha256'],new_cuda_checks=[])
    else:
      with torch.no_grad():
        for index, (images, labels) in enumerate(DataLoader(objects, batch_size=32, num_workers=2)):
            features = model.backbone(images.cuda())[-1]
            if features.shape[1:] != (384, 7, 7):
                raise ValueError('Unexpected actual spatial feature shape')
            for width in widths:
                value = pooled_features(features, width).flatten(1).cpu()
                if not torch.isfinite(value).all():
                    raise ValueError('Nonfinite actual training embeddings')
                training[width].append(value)
            targets.append(labels)
            if index % 40 == 0:
                print(json.dumps(dict(stage='actual_train_features', batch=index, elapsed_s=time.monotonic() - start)), flush=True)
      training = {width: torch.cat(values) for width, values in training.items()}
      targets = torch.cat(targets)
    old_features = np.load(args.global_reference / 'training_features.npz')
    np.testing.assert_array_equal(targets.numpy(), old_features['targets'])
    np.testing.assert_allclose(training[7].numpy(), old_features['features'], rtol=1e-4, atol=1e-5)
    training_control_max_abs = float(np.max(np.abs(training[7].numpy() - old_features['features'])))
    if args.reuse_cache:os.link(args.reuse_cache/'training_features.npz',output/'training_features.npz')
    else:np.savez_compressed(output / 'training_features.npz', targets=targets.numpy(),
        **{'center%d' % width: value.numpy() for width, value in training.items()})
    validation_features = {width: [] for width in widths}
    mapping, invalid, source_images = [], [], []
    with torch.no_grad():
        for image_index, (row, detections) in enumerate(zip(validation['images'], predictions)):
            path = data / row['file_name']
            if sha(path) != trace[row['file_name']]:
                raise ValueError('Proposal source pixels changed')
            image = cv2.imread(str(path))
            if image is None or image.shape[:2] != (row['height'], row['width']):
                raise ValueError('Source image geometry changed')
            source_images.append(dict(file_name=row['file_name'], sha256=sha(path)))
            crops, indices = [], []
            for proposal_index, detection in enumerate(detections):
                if detection['class_id'] not in [0, 1]:
                    continue
                x, y, right, bottom = detection['bbox_original']
                if right <= x or bottom <= y:
                    invalid.append((image_index, proposal_index))
                    continue
                if cached_validation is None:crops.append(crop_tensor(image, detection['bbox_original']))
                indices.append((image_index, proposal_index))
            if cached_validation is not None:mapping.extend(indices)
            for first in range(0, len(crops), 32):
                features = model.backbone(torch.stack(crops[first:first + 32]).cuda())[-1]
                for width in widths:
                    validation_features[width].append(pooled_features(features, width).flatten(1).cpu())
                mapping.extend(indices[first:first + 32])
            if image_index % 25 == 0:
                print(json.dumps(dict(stage='actual_val_features', image=image_index, rois=len(mapping))), flush=True)
    if cached_validation is not None:
        validation_features={width:torch.from_numpy(cached_validation['center%d'%width].copy())for width in widths}
        if any(value.shape!=(len(mapping),384)or not torch.isfinite(value).all()for value in validation_features.values()):
            raise ValueError('Incomplete/nonfinite cached validation embeddings')
        with torch.no_grad():
            for index in [0,len(mapping)//2,len(mapping)-1]:
                image_index,proposal_index=mapping[index];row=validation['images'][image_index]
                image=cv2.imread(str(data/row['file_name']));crop=crop_tensor(image,predictions[image_index][proposal_index]['bbox_original'])
                features=model.backbone(crop[None].cuda())[-1];checks={}
                for width in widths:
                    actual=pooled_features(features,width).flatten(1).cpu()[0];expected=validation_features[width][index]
                    if not torch.allclose(actual,expected,rtol=1e-4,atol=1e-5):raise ValueError('Cached spatial feature differs from actual CUDA')
                    checks[str(width)]=float((actual-expected).abs().max())
                cache_proof['new_cuda_checks'].append(dict(roi_index=index,pool_max_abs=checks))
        os.link(args.reuse_cache/'validation_features.npz',output/'validation_features.npz')
    else:
        validation_features = {width: torch.cat(values) for width, values in validation_features.items()}
        np.savez_compressed(output / 'validation_features.npz',
            **{'center%d' % width: value.numpy() for width, value in validation_features.items()})
    prior_predictions = json.loads((args.global_reference / 'predictions.json').read_bytes())
    prior_probabilities = torch.tensor([prior_predictions[image_index][proposal_index]['refiner_probabilities'] for image_index, proposal_index in mapping])
    prior = torch.load(str(args.global_reference / 'fitted.pt'), map_location='cpu')['state_dict']
    global_logits = validation_features[7] @ prior['classifier.weight'].reshape(3, 384).t() + prior['classifier.bias']
    if not torch.allclose(global_logits.softmax(1), prior_probabilities, rtol=1e-4, atol=1e-4):
        raise ValueError('Actual saved GAP control probabilities differ')
    global_control_max_abs = float((global_logits.softmax(1) - prior_probabilities).abs().max())
    if cache_proof:(output/'cache_resume_verification.json').write_text(json.dumps(cache_proof,indent=2))
    summaries = {}
    for width in widths:
        features = training[width]
        mean, scale = features.mean(0), features.std(0, unbiased=False).clamp_min(1e-6)
        normalized = (features - mean) / scale
        head = torch.nn.Linear(384, 3)
        with torch.no_grad():
            head.weight.zero_()
            head.bias.zero_()
        class_weights = len(targets) / (3 * torch.bincount(targets).float())
        optimizer = torch.optim.Adam(head.parameters(), lr=.02)
        fit_trace = []
        for step in range(1200):
            optimizer.zero_grad(set_to_none=True)
            logits = head(normalized)
            loss = torch.nn.functional.cross_entropy(logits, targets, weight=class_weights) + .001 * head.weight.square().sum()
            if not torch.isfinite(loss):
                raise ValueError('Nonfinite actual head fitting loss')
            loss.backward()
            if not all(torch.isfinite(parameter.grad).all() for parameter in head.parameters()):
                raise ValueError('Nonfinite actual head gradient')
            optimizer.step()
            if step % 400 == 0 or step == 1199:
                fit_trace.append(dict(step=step, loss=float(loss.detach())))
        with torch.no_grad():
            weight = head.weight / scale[None]
            bias = head.bias - weight @ mean
            folded, expected = features @ weight.t() + bias, head(normalized)
            if not torch.allclose(folded, expected, rtol=1e-4, atol=1e-4):
                raise ValueError('Folded head differs')
            scores = (validation_features[width] @ weight.t() + bias).softmax(1).numpy()
            refined = copy.deepcopy(predictions)
            for image_index, proposal_index in invalid:
                refined[image_index][proposal_index]['confidence'] = 0.
            for (image_index, proposal_index), probability in zip(mapping, scores):
                detection = refined[image_index][proposal_index]
                detection['original_confidence'] = detection['confidence']
                detection['refiner_probabilities'] = probability.tolist()
                detection['confidence'] *= float(probability[detection['class_id']])
            unchanged = all([row for row in before if row['class_id'] not in [0, 1]] ==
                [row for row in after if row['class_id'] not in [0, 1]] for before, after in zip(predictions, refined))
            if not unchanged:
                raise ValueError('Other four prediction classes changed')
            model.classifier.weight.copy_(weight[:, :, None, None].cuda())
            model.classifier.bias.copy_(bias.cuda())
        directory = output / ('center%d' % width)
        directory.mkdir()
        state = {name: value.detach().cpu().clone() for name, value in model.state_dict().items()}
        torch.save(dict(state_dict=state, model_kind='efficientnet_b3_center_pool_roi', pool_size=width,
            fit_completed=True, classes=manifest['classes'], training_manifest_sha256=sha(args.manifest),
            pretrained_sha256=sha(args.pretrained), fit_trace=fit_trace), directory / 'fitted.pt')
        (directory / 'predictions.json').write_text(json.dumps(refined))
        report = dict(pool_size=width, refined=metrics(Samples(data, 'val'), refined),
            unselected_four_exactly_unchanged=unchanged, evaluated_proposals=len(mapping),
            annotations_sha256=sha(data / 'instances_val.json'), source_images=source_images,
            checkpoint_sha256=sha(directory / 'fitted.pt'), pretrained_sha256=sha(args.pretrained),
            training_manifest_sha256=sha(args.manifest), proposals_sha256=sha(args.proposals),
            fit_trace=fit_trace, folded_max_abs=float((folded - expected).abs().max()),
            score_rule='Same native1.4context and raw detector score times same-class softmax. Constant centered feature window only.',
            model_kind='efficientnet_b3_center_pool_roi',
            scope='FP32 proposal classification ablation with frozen official backbone and identical train/val data. CPU fits only the small head; selected deployable slice/pool/Conv still requires ONNX and BPU verification.')
        (directory / 'comparison.json').write_text(json.dumps(report, indent=2))
        summaries[str(width)] = {name: row['ap50'] for name, row in report['refined']['per_class'].items()}
        print(json.dumps(dict(center_width=width, ap50=summaries[str(width)])), flush=True)
    (output / 'comparison.json').write_text(json.dumps(dict(results=summaries, actual_training_regions=len(manifest['records']),
        training_contexts=list(objects.contexts), actual_val_rois=len(mapping), training_gap_control_max_abs=training_control_max_abs,
        validation_gap_probability_control_max_abs=global_control_max_abs, cache_resume=cache_proof,elapsed_s=time.monotonic() - start,
        source_sha256={str(path): sha(path) for path in [Path(__file__), Path(__file__).with_name('native_refiner_pool.py')]},
        scope='Four train-only zero-initialized linear heads fitted on actual CUDA spatial features; fixed validation only, final test sealed. Original global refiner and deployment unchanged.'), indent=2))


if __name__ == '__main__':
    main()
