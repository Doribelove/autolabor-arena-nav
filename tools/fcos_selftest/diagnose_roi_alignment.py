#!/usr/bin/env python3
"""Validation-only diagnosis: native GT crop classification vs proposal overlap.

GT crops diagnose the classifier; they do not form detection predictions or AP.
"""
import argparse
import collections
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np
import torch

from native_refiner import build_refiner, crop_tensor
from train_native import overlap


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


@torch.no_grad()
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--manifest', type=Path, required=True)
    parser.add_argument('--checkpoint', type=Path, required=True)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--proposals', type=Path, required=True)
    parser.add_argument('--refined-predictions', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    torch.set_num_threads(4)
    cv2.setNumThreads(1)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    manifest = json.loads(args.manifest.read_bytes())
    data = Path(manifest['data'])
    validation = json.loads((data / 'instances_val.json').read_bytes())
    if sha(data / 'instances_val.json') != manifest['protected_split_sha256']['instances_val.json']:
        raise ValueError('Fixed validation identity changed')
    reference = json.loads((args.proposals.parent / 'comparison.json').read_bytes())
    if reference['annotations_sha256'] != sha(data / 'instances_val.json'):
        raise ValueError('Expected the fixed validation proposals')
    trace = {row['file_name']: row['image_sha256'] for row in reference['trace']}
    predictions = json.loads(args.proposals.read_bytes())['full']
    refined = json.loads(args.refined_predictions.read_bytes())
    refined_reference = json.loads((args.refined_predictions.parent / 'comparison.json').read_bytes())
    if refined_reference['proposals_sha256'] != sha(args.proposals) or refined_reference['checkpoint_sha256'] != sha(args.checkpoint):
        raise ValueError('Classifier/proposal control differs')
    if len(predictions) != len(validation['images']) or len(refined) != len(predictions):
        raise ValueError('Incomplete fixed-validation inputs')
    saved = torch.load(str(args.checkpoint), map_location='cpu')
    if saved['training_manifest_sha256'] != sha(args.manifest) or not saved.get('trained'):
        raise ValueError('Fitted classifier source identity differs')
    model = build_refiner(args.source).cuda().eval()
    model.load_state_dict(saved['state_dict'], strict=True)
    by_image = collections.defaultdict(list)
    for annotation in validation['annotations']:
        if annotation['category_id'] in [1, 2]:
            by_image[annotation['image_id']].append(annotation)
    records = []
    for index, (row, candidates, rescored) in enumerate(zip(validation['images'], predictions, refined)):
        if not by_image[row['id']]:
            continue
        path = data / row['file_name']
        if sha(path) != trace[row['file_name']]:
            raise ValueError('Actual source pixels changed')
        image = cv2.imread(str(path))
        for gt in by_image[row['id']]:
            category = gt['category_id'] - 1
            x, y, width, height = gt['bbox']
            box = np.array([x, y, x + width, y + height])
            logits = model(crop_tensor(image, box)[None].cuda())
            probability = logits.softmax(1).cpu()[0].numpy()
            ious = overlap(box, np.array([p['bbox_original'] for p in candidates]).reshape(-1, 4))
            same = [j for j, p in enumerate(candidates) if p['class_id'] == category]
            nearest = max(same, key=lambda j: ious[j]) if same else None
            best_any = int(ious.argmax()) if len(ious) else None
            matching = [j for j in same if ious[j] >= .5]
            records.append(dict(image_index=index, file_name=row['file_name'], image_sha256=trace[row['file_name']],
                annotation_id=gt['id'], category=category, bbox_xyxy=box.tolist(),
                native_gt_crop_probabilities=probability.tolist(), native_gt_crop_argmax=int(probability.argmax()),
                best_same_class_iou=float(ious[nearest]) if nearest is not None else 0.,
                best_any_class_iou=float(ious[best_any]) if best_any is not None else 0.,
                best_any_class=None if best_any is None else candidates[best_any]['class_id'],
                nearest_same_proposal=None if nearest is None else dict(raw=candidates[nearest], refined=rescored[nearest]),
                maximum_matched_raw_score=max([candidates[j]['confidence'] for j in matching], default=0.),
                maximum_matched_refined_score=max([rescored[j]['confidence'] for j in matching], default=0.)))
    summary = {}
    for category, name in [(0, 'cigarette'), (1, 'paper')]:
        rows = [row for row in records if row['category'] == category]
        summary[name] = dict(objects=len(rows),
            native_gt_crop_correct=sum(row['native_gt_crop_argmax'] == category for row in rows),
            native_gt_crop_argmax_counts=dict(collections.Counter(row['native_gt_crop_argmax'] for row in rows)),
            same_proposal_coverage={str(t): sum(row['best_same_class_iou'] >= t for row in rows) for t in [.1, .3, .5]},
            any_proposal_coverage_iou50=sum(row['best_any_class_iou'] >= .5 for row in rows),
            matched_raw_score04=sum(row['maximum_matched_raw_score'] >= .4 for row in rows),
            matched_refined_score04=sum(row['maximum_matched_refined_score'] >= .4 for row in rows))
    args.output.mkdir(parents=True, exist_ok=False)
    report = dict(summary=summary, records=records, checkpoint_sha256=sha(args.checkpoint),
        manifest_sha256=sha(args.manifest), annotation_sha256=sha(data / 'instances_val.json'),
        proposals_sha256=sha(args.proposals), refined_predictions_sha256=sha(args.refined_predictions),
        source_sha256=sha(__file__),
        scope='Validation-only oracle crop classification and unmodified actual proposal geometry diagnosis. GT crop outcomes are not detection AP, vehicle accuracy or deployable detections. Final tests untouched.')
    (args.output / 'diagnosis.json').write_text(json.dumps(report, indent=2))
    (args.output / 'source.py').write_bytes(Path(__file__).read_bytes())
    print(json.dumps(summary), flush=True)


if __name__ == '__main__':
    main()
