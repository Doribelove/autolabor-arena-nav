#!/usr/bin/env python3
"""Describe fixed-validation misses/false positives from saved predictions."""
import argparse
import collections
import hashlib
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from train_native import Samples, overlap


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--predictions', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    data = Samples(args.data, 'val')
    predictions = json.loads(args.predictions.read_text())
    if len(data) != len(predictions):
        raise ValueError('Validation rows and predictions differ')
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    result = {}
    for category, name in [(0, 'cigarette'), (1, 'paper')]:
        objects, ranked = [], []
        truth = {}
        for index, row in enumerate(data.rows):
            if category not in row['supervised_classes']:
                continue
            gt = np.array([box[:4] for box in data.boxes[row['id']] if int(box[4]) == category]).reshape(-1, 4)
            truth[index] = gt
            candidates = predictions[index]
            boxes = np.array([p['bbox_original'] for p in candidates]).reshape(-1, 4)
            for box in gt:
                ious = overlap(box, boxes)
                scale = min(896 / row['width'], 896 / row['height'])
                same = [j for j, p in enumerate(candidates) if p['class_id'] == category]
                scores = {str(t): max([p['confidence'] for j, p in enumerate(candidates)
                    if j in same and ious[j] >= t], default=0.) for t in [.1, .3, .5]}
                any_match = [j for j, p in enumerate(candidates) if ious[j] >= .5]
                best = max(any_match, key=lambda j: candidates[j]['confidence']) if any_match else None
                short = float(min(box[2] - box[0], box[3] - box[1]) * scale)
                objects.append(dict(image_index=index, file_name=row['file_name'],
                    bbox=box.tolist(), short_side_896_px=short,
                    size_bin='lt8' if short < 8 else '8to16' if short < 16 else '16to32' if short < 32 else 'ge32',
                    best_same_class_confidence_by_iou=scores,
                    best_same_class_iou=float(max(ious[same], default=0.)),
                    highest_confidence_class_at_iou50=None if best is None else candidates[best]['class_id']))
            ranked.extend((p['confidence'], index, p) for p in candidates
                if p['class_id'] == category and p['confidence'] >= .4)
        used = {index: set() for index in truth}
        false_positives = []
        for score, index, prediction in sorted(ranked, key=lambda v: -v[0]):
            box = np.array(prediction['bbox_original'])
            ious = overlap(box, truth[index])
            match = int(ious.argmax()) if len(ious) else -1
            hit = match >= 0 and ious[match] >= .5 and match not in used[index]
            if hit:
                used[index].add(match)
                continue
            known = data.boxes[data.rows[index]['id']]
            other = np.array([b[:4] for b in known]).reshape(-1, 4)
            overlaps = overlap(box, other)
            best = int(overlaps.argmax()) if len(overlaps) else None
            false_positives.append(dict(image_index=index,
                file_name=data.rows[index]['file_name'], bbox=box.tolist(), confidence=score,
                max_known_object_iou=float(max(overlaps, default=0.)),
                nearest_known_class=None if best is None else int(known[best][4])))
        summaries = {}
        for size in ['all', 'lt8', '8to16', '16to32', 'ge32']:
            subset = objects if size == 'all' else [o for o in objects if o['size_bin'] == size]
            summaries[size] = dict(objects=len(subset),
                candidate_coverage_iou50_by_confidence={str(t): sum(o['best_same_class_confidence_by_iou']['0.5'] >= t for o in subset) / max(1, len(subset)) for t in [.05, .1, .2, .4]},
                no_same_class_iou30_candidate=sum(o['best_same_class_confidence_by_iou']['0.3'] == 0 for o in subset))
        result[name] = dict(size_summary=summaries, objects=objects,
            false_positives_at_confidence04=false_positives,
            false_positive_known_class_counts=dict(collections.Counter(
                str(p['nearest_known_class']) for p in false_positives if p['max_known_object_iou'] >= .5)))
        previews = [('FP %.2f' % p['confidence'], p) for p in false_positives[:24]]
        misses = sorted(objects, key=lambda o: (o['best_same_class_confidence_by_iou']['0.5'], o['short_side_896_px']))
        previews += [('GT missed at .4', p) for p in misses if p['best_same_class_confidence_by_iou']['0.5'] < .4][:24]
        for first in range(0, len(previews), 12):
            canvas = Image.new('RGB', (1200, 900), 'white')
            text = ImageDraw.Draw(canvas)
            for j, (label, record) in enumerate(previews[first:first + 12]):
                image = Image.open(args.data / record['file_name']).convert('RGB')
                draw = ImageDraw.Draw(image)
                for box in truth[record['image_index']]:
                    draw.rectangle(box.tolist(), outline='lime', width=3)
                draw.rectangle(record['bbox'], outline='red' if label.startswith('FP') else 'cyan', width=3)
                image.thumbnail((292, 270))
                x, y = j % 4 * 300, j // 4 * 300
                canvas.paste(image, (x, y + 27))
                text.text((x + 2, y + 3), label + ' ' + Path(record['file_name']).stem[:18], fill='black')
            canvas.save(out / (name + '_errors_%02d.jpg' % (first // 12)))
    report = dict(data_manifest_sha256=sha(args.data / 'manifest.json'),
        validation_annotations_sha256=sha(args.data / 'instances_val.json'),
        predictions_sha256=sha(args.predictions), script_sha256=sha(__file__), classes=result,
        scope='Fixed validation only. GT candidate coverage is not one-to-one matched recall. Missing candidates below saved decode cutoff are unknown; source-supervised classes only. Test files not read.')
    (out / 'errors.json').write_text(json.dumps(report, indent=2))
    print(json.dumps({c: dict(size_summary=v['size_summary'],
        false_positives=len(v['false_positives_at_confidence04']),
        known_confusions=v['false_positive_known_class_counts']) for c, v in result.items()}, indent=2))


if __name__ == '__main__':
    main()
