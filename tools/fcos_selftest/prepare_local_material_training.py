#!/usr/bin/env python3
"""Append explicitly reviewed task labels from local material annotations.

Material-paper is not itself a task label. Every admitted source box needs an
explicit cigarette/paper decision; unreviewed parents stay outside training.
"""
import argparse
import collections
import hashlib
import json
import os
from pathlib import Path


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--base-data', type=Path, required=True)
    parser.add_argument('--audit', type=Path, required=True)
    parser.add_argument('--review', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    base = args.base_data.resolve()
    audit = json.loads(args.audit.read_bytes())
    review = json.loads(args.review.read_bytes())
    if review['audit_sha256'] != sha(args.audit) or not review['review_complete']:
        raise ValueError('Expected a completed, identity-matched review')
    if audit['base_manifest_sha256'] != sha(base / 'manifest.json'):
        raise ValueError('Audited dataset identity differs')
    rows = {row['review_id']: row for row in audit['records'] if row.get('selected_for_review')}
    decisions = {row['review_id']: row for row in review['decisions']}
    if set(rows) != set(decisions) or len(decisions) != len(review['decisions']):
        raise ValueError('Review must cover every selected parent exactly once')
    chosen = []
    for key, decision in decisions.items():
        row = rows[key]
        if decision['sha256'] != row['sha256'] or decision['decision'] not in ['accept', 'exclude']:
            raise ValueError('Invalid parent decision/identity')
        if decision['decision'] == 'exclude':
            continue
        if not row['eligible_for_review'] or row['orientation'] != 1:
            raise ValueError('Excluded source parent cannot enter training')
        if sha(row['path']) != row['sha256'] or sha(row['label_path']) != row['label_sha256']:
            raise ValueError('Original source pixels or labels changed')
        objects = decision['objects']
        if sorted(obj['source_box_index'] for obj in objects) != list(range(len(row['paper_boxes_px']))):
            raise ValueError('Every original material-paper box must be accounted for')
        if any(obj['target_class_id'] not in [0, 1] for obj in objects):
            raise ValueError('Only explicitly reviewed cigarette/paper targets are supported')
        boxes = [tuple(row['paper_boxes_px'][obj['source_box_index']]) for obj in objects]
        if len(set(boxes)) != len(boxes):
            raise ValueError('Repeated source boxes need a separate correction review')
        chosen.append((row, decision))
    if not chosen:
        raise ValueError('No admitted parents')
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    (out / 'images').mkdir()
    (out / 'resized896').mkdir()
    train = json.loads((base / 'instances_train.json').read_bytes())
    existing = {row['file_name'] for row in train['images']}
    preserved = {}
    for split in ['val', 'test', 'external_val', 'external_test']:
        name = 'instances_' + split + '.json'
        raw = (base / name).read_bytes()
        (out / name).write_bytes(raw)
        preserved[name] = sha(out / name)
        existing.update(row['file_name'] for row in json.loads(raw)['images'])
    for name in sorted(existing):
        os.link(base / name, out / name)
    for path in (base / 'resized896').glob('*.png'):
        os.link(path, out / 'resized896' / path.name)
    next_image = max(row['id'] for row in train['images']) + 1
    next_annotation = max(row['id'] for row in train['annotations']) + 1
    records = []
    for row, decision in sorted(chosen, key=lambda item: item[0]['sha256']):
        name = 'images/local_task_' + row['sha256'][:20] + Path(row['path']).suffix.lower()
        if (out / name).exists():
            raise ValueError('Image path collision')
        os.link(row['path'], out / name)
        classes = sorted({obj['target_class_id'] for obj in decision['objects']})
        train['images'].append(dict(id=next_image, file_name=name, width=row['width'], height=row['height'],
            supervised_classes=classes, source='local_task_review', group=row['family']))
        for obj in decision['objects']:
            x, y, right, bottom = row['paper_boxes_px'][obj['source_box_index']]
            if not 0 <= x < right <= row['width'] or not 0 <= y < bottom <= row['height']:
                raise ValueError('Invalid source geometry')
            width, height = right - x, bottom - y
            train['annotations'].append(dict(id=next_annotation, image_id=next_image,
                category_id=obj['target_class_id'] + 1, bbox=[x, y, width, height], area=width * height,
                iscrowd=0, source='local_material_paper_task_visual_review',
                original_material_class_id=2, source_box_index=obj['source_box_index']))
            next_annotation += 1
        records.append(dict(file_name=name, source_path=row['path'], source_label_path=row['label_path'],
            sha256=row['sha256'], source_label_sha256=row['label_sha256'], family=row['family'],
            task_objects=decision['objects'], original_material_boxes=row['paper_boxes_px']))
        next_image += 1
    (out / 'instances_train.json').write_text(json.dumps(train))
    (out / 'preparation_source.py').write_bytes(Path(__file__).read_bytes())
    manifest = dict(training_eligible=True, base_data=str(base), base_manifest_sha256=sha(base / 'manifest.json'),
        audit=str(args.audit.resolve()), audit_sha256=sha(args.audit),
        review=str(args.review.resolve()), review_sha256=sha(args.review),
        total_train_images=len(train['images']), total_train_objects=len(train['annotations']),
        added_images=len(records), added_task_objects=dict(collections.Counter(
            str(obj['target_class_id']) for row in records for obj in row['task_objects'])),
        preserved_split_sha256=preserved, records=records, classes=[c['name'] for c in train['categories']],
        annotation_kind='Original user-local material-paper boxes, explicit Codex visual task relabeling. Not independent human GT. No source labels or pixels edited.',
        supervision='Only each admitted target class is supervised in the new parent. Other classes remain unknown. Excluded/uncertain objects are not converted to negatives.',
        evaluation_scope='Original source-family train roles and fixed four evaluation files retained. Exact/D4 filtering does not prove physical scene independence.',
        script_sha256=sha(__file__))
    (out / 'manifest.json').write_text(json.dumps(manifest, indent=2))
    print(json.dumps({key: manifest[key] for key in ['added_images', 'added_task_objects', 'total_train_images', 'total_train_objects']}))


if __name__ == '__main__':
    main()
