#!/usr/bin/env python3
"""Cache actual FP32 ROI embeddings, verifying all existing six-way predictions."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import time

import cv2
import numpy as np
import torch

from fit_six_class_refiner import unique_objects
from native_refiner import build_refiner, crop_tensor
from train_native import ROOT, Samples


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--checkpoint', type=Path, required=True)
    parser.add_argument('--proposals', type=Path, required=True)
    parser.add_argument('--reference', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    torch.set_num_threads(4)
    cv2.setNumThreads(1)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    state = torch.load(str(args.checkpoint), map_location='cpu')
    if state['model_kind'] != 'six_exclusive_roi_classifier' or state['data_manifest_sha256'] != sha(args.data / 'manifest.json'):
        raise ValueError('Expected actual clean six-way classifier')
    reference_meta = json.loads((args.reference.parent / 'comparison.json').read_bytes())
    if reference_meta['data_manifest_sha256'] != state['data_manifest_sha256']:
        raise ValueError('Expected clean fixed-validation six-way reference')
    manifest = json.loads((args.data / 'manifest.json').read_bytes())
    for name, digest in manifest['preserved_split_sha256'].items():
        if sha(args.data / name) != digest:
            raise ValueError('Protected annotation identity changed')
    proposal_meta = json.loads((args.proposals.parent / 'comparison.json').read_bytes())
    if proposal_meta['annotations_sha256'] != sha(args.data / 'instances_val.json'):
        raise ValueError('Expected actual fixed-validation proposals')
    trace = {row['file_name']: row['image_sha256'] for row in proposal_meta['trace']}
    dataset = Samples(args.data, 'val')
    proposals, reference = json.loads(args.proposals.read_bytes()), json.loads(args.reference.read_bytes())
    if len(proposals) != len(dataset) or len(reference) != len(dataset):
        raise ValueError('Incomplete actual validation rows')
    model = build_refiner(ROOT / 'runtime/fcos_selftest_20261107/Heal-main').cuda().eval()
    model.classifier = torch.nn.Conv2d(384, 6, 1).cuda()
    model.load_state_dict(state['state_dict'], strict=True)
    args.output.mkdir(parents=True, exist_ok=False)
    started, records, max_delta, total = time.monotonic(), [], 0., 0
    with torch.no_grad():
        for i, (row, original, expected) in enumerate(zip(dataset.rows, proposals, reference)):
            path = args.data / row['file_name']
            if sha(path) != trace[row['file_name']]:
                raise ValueError('Source validation pixels changed')
            image = cv2.imread(str(path))
            actual = copy.deepcopy(original)
            valid = []
            for j, prediction in enumerate(actual):
                x, y, right, bottom = prediction['bbox_original']
                if right > x and bottom > y:
                    valid.append(j)
                else:
                    prediction['confidence'] = 0.
            features = []
            for first in range(0, len(valid), 32):
                indices = valid[first:first + 32]
                inputs = torch.stack([crop_tensor(image, actual[j]['bbox_original'], context=1.4) for j in indices]).cuda()
                value = model.pool(model.backbone(inputs)[-1]).flatten(1)
                if not torch.isfinite(value).all():
                    raise ValueError('Nonfinite actual frozen feature')
                features.append(value.cpu().numpy())
                probabilities = model.classifier(value[:, :, None, None]).flatten(1).softmax(1).cpu().numpy()
                for index, probability in zip(indices, probabilities):
                    actual[index]['class_id'] = int(probability.argmax())
                    actual[index]['confidence'] *= float(probability[actual[index]['class_id']])
            actual = unique_objects(actual)
            key = lambda p: (p['class_id'], *p['bbox_original'])
            a, b = sorted(actual, key=key), sorted(expected, key=key)
            if len(a) != len(b) or [key(p) for p in a] != [key(p) for p in b]:
                raise ValueError('Actual cached six-way boxes/classes differ from reference')
            difference = max([abs(x['confidence'] - y['confidence']) for x, y in zip(a, b)] or [0.])
            if difference > 1e-6:
                raise ValueError('Actual cached six-way probabilities differ from reference')
            max_delta = max(max_delta, difference)
            feature_path = args.output / ('features_%04d.npz' % i)
            array = np.concatenate(features) if features else np.empty((0, 384), np.float32)
            np.savez_compressed(feature_path, features=array)
            records.append(dict(file_name=row['file_name'], image_sha256=trace[row['file_name']],
                proposals=original, valid_indices=valid, features=feature_path.name,
                feature_sha256=sha(feature_path), control_predictions=expected))
            total += len(valid)
            if i % 25 == 0:
                print(json.dumps(dict(image=i, roi_features=total, elapsed_s=time.monotonic() - started)), flush=True)
    index = args.output / 'index.jsonl'
    index.write_text(''.join(json.dumps(row) + '\n' for row in records))
    report = dict(status='complete', data=str(args.data.resolve()), data_manifest_sha256=state['data_manifest_sha256'],
        checkpoint_sha256=sha(args.checkpoint), reference_sha256=sha(args.reference), proposals_sha256=sha(args.proposals),
        index_sha256=sha(index), validation_images=len(records), roi_features=total,
        feature_dtype='float32', original_predictions_max_absolute_difference=max_delta,
        protected_split_sha256=manifest['preserved_split_sha256'], source_sha256=sha(__file__),
        elapsed_s=time.monotonic() - started,
        scope='Actual fixed-val CUDA pooled embeddings; all decoded reference classes/boxes exact, scores within1e-6. No GT-conditioned proposals, final test or vehicle operation.')
    (args.output / 'manifest.json').write_text(json.dumps(report, indent=2))
    (args.output / 'source.py').write_bytes(Path(__file__).read_bytes())
    print(json.dumps(report), flush=True)


if __name__ == '__main__':
    main()
