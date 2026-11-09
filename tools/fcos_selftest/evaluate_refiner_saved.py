#!/usr/bin/env python3
"""Apply an already fitted refiner to fixed-validation detector proposals."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import time

import cv2
import numpy as np
import torch

from native_refiner import build_refiner, crop_tensor
from train_native import Samples, metrics


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--manifest', type=Path, required=True)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--checkpoint', type=Path, required=True)
    parser.add_argument('--proposals', type=Path, required=True)
    parser.add_argument('--mode', choices=['full', 'tiled'], default='full')
    parser.add_argument('--focus-classes', type=int, choices=[0, 1], nargs='+', default=[0, 1])
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    torch.set_num_threads(4)
    cv2.setNumThreads(1)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    manifest = json.loads(args.manifest.read_bytes())
    data = Path(manifest['data'])
    if sha(data / 'manifest.json') != manifest['data_manifest_sha256']:
        raise ValueError('Canonical data identity changed')
    validation_path = data / 'instances_val.json'
    doc = json.loads(validation_path.read_bytes())
    reference = json.loads((args.proposals.parent / 'comparison.json').read_bytes())
    if reference['annotations_sha256'] != sha(validation_path):
        raise ValueError('Expected proposals from the fixed validation annotations')
    trace = {row['file_name']: row['image_sha256'] for row in reference['trace']}
    if set(trace) != {row['file_name'] for row in doc['images']}:
        raise ValueError('Proposal source image identities are incomplete')
    saved = torch.load(str(args.checkpoint), map_location='cpu')
    if not saved.get('trained') or saved['classes'] != ['cigarette', 'paper', 'other'] or saved['training_manifest_sha256'] != sha(args.manifest):
        raise ValueError('Refiner weights/training manifest differ')
    model = build_refiner(args.source).cuda().eval()
    model.load_state_dict(saved['state_dict'], strict=True)
    document = json.loads(args.proposals.read_bytes())
    prediction_format = 'flat_list' if isinstance(document, list) else args.mode
    predictions = document if isinstance(document, list) else document[args.mode]
    if len(predictions) != len(doc['images']):
        raise ValueError('Incomplete validation predictions')
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    (output / 'source.py').write_bytes(Path(__file__).read_bytes())
    refined, source_images = copy.deepcopy(predictions), []
    evaluated = invalid = 0
    start = time.monotonic()
    with torch.no_grad():
        for index, (row, proposals) in enumerate(zip(doc['images'], refined)):
            path = data / row['file_name']
            digest = sha(path)
            if digest != trace[row['file_name']]:
                raise ValueError('Proposal source pixels changed')
            image = cv2.imread(str(path))
            if image is None or image.shape[:2] != (row['height'], row['width']):
                raise ValueError('Unexpected source image dimensions')
            source_images.append(dict(file_name=row['file_name'], sha256=digest))
            crops, pending = [], []
            for proposal in proposals:
                if proposal['class_id'] not in args.focus_classes:
                    continue
                x, y, right, bottom = proposal['bbox_original']
                if right <= x or bottom <= y:
                    proposal['confidence'] = 0.
                    invalid += 1
                    continue
                crops.append(crop_tensor(image, [x, y, right, bottom], context=1.4))
                pending.append(proposal)
            for first in range(0, len(crops), 32):
                logits = model(torch.stack(crops[first:first + 32]).cuda())
                if not torch.isfinite(logits).all():
                    raise ValueError('Non-finite actual ROI logits')
                probabilities = logits.softmax(1).cpu().numpy()
                raw = logits.cpu().numpy()
                for proposal, probability, logit in zip(pending[first:first + 32], probabilities, raw):
                    proposal['original_confidence'] = proposal['confidence']
                    proposal['refiner_probabilities'] = probability.tolist()
                    proposal['refiner_logits'] = logit.tolist()
                    proposal['confidence'] *= float(probability[proposal['class_id']])
                    evaluated += 1
            if index % 25 == 0:
                print(json.dumps(dict(image=index, classified=evaluated)), flush=True)
    unchanged = all([p for p in before if p['class_id'] not in args.focus_classes] ==
                    [p for p in after if p['class_id'] not in args.focus_classes]
                    for before, after in zip(predictions, refined))
    if not unchanged:
        raise ValueError('Unselected detection classes changed')
    (output / 'predictions.json').write_text(json.dumps(refined))
    report = dict(checkpoint_sha256=sha(args.checkpoint), manifest_sha256=sha(args.manifest),
        proposals_sha256=sha(args.proposals), proposal_checkpoint=reference['checkpoint'],
        annotations_sha256=sha(validation_path), source_images=source_images, mode=args.mode,
        prediction_format=prediction_format,
        proposal_origin=reference.get('prediction_modes', {}).get(args.proposals.name, args.mode),
        focus_classes=args.focus_classes, evaluated_proposals=evaluated, invalid_empty_proposals=invalid,
        original=metrics(Samples(data, 'val'), predictions), refined=metrics(Samples(data, 'val'), refined),
        unselected_classes_exactly_unchanged=unchanged, elapsed_s=time.monotonic() - start,
        score_rule='Original score * softmax probability for the same focus class; context1.4. No new detector boxes, threshold search, GT filtering or NMS.',
        source_sha256={str(path): sha(path) for path in [Path(__file__), Path(__file__).with_name('native_refiner.py')]},
        environment=dict(torch=torch.__version__, opencv=cv2.__version__, numpy=np.__version__),
        scope='Actual fixed-validation detector proposal ROI scoring. No optimizer, test split, HBM or vehicle inference.')
    (output / 'comparison.json').write_text(json.dumps(report, indent=2))
    print(json.dumps({key: report[key] for key in ['original', 'refined', 'evaluated_proposals', 'elapsed_s']}), flush=True)


if __name__ == '__main__':
    main()
