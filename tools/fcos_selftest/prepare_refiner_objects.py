#!/usr/bin/env python3
"""Train-only object crops for a cigarette/paper/other proposal refiner.

Known non-task objects come from reviewed author-labeled crops. An unlabeled
region is never assumed to be empty background.
"""
import argparse
import collections
import hashlib
import json
from pathlib import Path


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def intersect(a, b):
    return max(0., min(a[2], b[2]) - max(a[0], b[0])) * max(0., min(a[3], b[3]) - max(a[1], b[1]))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--hard-crop-data', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    data = args.data.resolve()
    manifest = json.loads((data / 'manifest.json').read_bytes())
    if not manifest['training_eligible']:
        raise ValueError('Training source has not been finalized')
    annotations = data / 'instances_train.json'
    doc = json.loads(annotations.read_bytes())
    images = {row['id']: row for row in doc['images']}
    records, rejected = [], collections.Counter()
    identities = {}

    def append(row, box, category, provenance):
        x, y, right, bottom = box
        if not 0 <= x < right <= row['width'] or not 0 <= y < bottom <= row['height']:
            raise ValueError('Invalid training object geometry')
        if min(right - x, bottom - y) < 2 or max(right - x, bottom - y) < 8:
            rejected['too_few_native_pixels'] += 1
            return
        path = data / row['file_name']
        identities.setdefault(row['file_name'], sha(path))
        records.append(dict(file_name=row['file_name'], sha256=identities[row['file_name']],
            width=row['width'], height=row['height'], bbox_xyxy=box, target=category,
            group=row['group'], source=row['source'], provenance=provenance))

    for annotation in doc['annotations']:
        row = images[annotation['image_id']]
        if row['source'] == 'taco_hard_crop':
            rejected['duplicate_task_annotation_in_derived_crop'] += 1
            continue
        category = annotation['category_id'] - 1
        if category not in row['supervised_classes']:
            raise ValueError('Annotation class is not declared supervised')
        x, y, width, height = annotation['bbox']
        append(row, [x, y, x + width, y + height], category if category in [0, 1] else 2,
               dict(kind='training_task_annotation', annotation_id=annotation['id'], original_task_class_id=category))

    hard = args.hard_crop_data.resolve()
    hard_manifest = json.loads((hard / 'manifest.json').read_bytes())
    if not hard_manifest['training_eligible']:
        raise ValueError('Confuser crops have not been reviewed')
    by_name = {row['file_name']: row for row in doc['images']}
    for record in hard_manifest['reviewed_records']:
        row = by_name[record['file_name']]
        if row['source'] != 'taco_hard_crop' or sha(hard / row['file_name']) != record['sha256']:
            raise ValueError('Reviewed non-task source identity differs')
        box = record['chosen_object_in_crop']
        if any(a['category_id'] - 1 in [0, 1] and intersect(box,
               [a['bbox'][0], a['bbox'][1], a['bbox'][0] + a['bbox'][2], a['bbox'][1] + a['bbox'][3]]) > 0
               for a in record['known_task_annotations']):
            rejected['confuser_box_intersects_known_focus_target'] += 1
            continue
        append(row, box, 2, dict(kind='reviewed_author_non_focus_object',
            category=record['source_category'], original_annotation_id=record['original_annotation_id'],
            original_image_id=record['original_image_id'], parent_sha256=record['parent_sha256']))

    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    report = dict(training_eligible=True, data=str(data), data_manifest_sha256=sha(data / 'manifest.json'),
        training_annotations_sha256=sha(annotations), hard_crop_manifest_sha256=sha(hard / 'manifest.json'),
        classes=['cigarette', 'paper', 'other'], records=records,
        target_counts=dict(collections.Counter(str(row['target']) for row in records)),
        source_counts=dict(collections.Counter(row['source'] for row in records)), rejected=dict(rejected),
        protected_split_sha256={name: sha(data / name) for name in
            ['instances_val.json', 'instances_test.json', 'instances_external_val.json', 'instances_external_test.json']},
        annotation_scope='Known train objects only. Existing reviewed visual task relabels retain their provenance. No arbitrary background pseudo-labels or detector outputs used as truth.',
        evaluation_scope='A classifier crop score is not detection accuracy. Evaluate actual FCOS proposal ROIs on the fixed validation images, then quantize/measure the whole cascade before any deployment. Final test remains sealed.',
        script_sha256=sha(__file__))
    (output / 'manifest.json').write_text(json.dumps(report, indent=2))
    (output / 'preparation_source.py').write_bytes(Path(__file__).read_bytes())
    print(json.dumps({key: report[key] for key in ['target_counts', 'source_counts', 'rejected']}))


if __name__ == '__main__':
    main()
