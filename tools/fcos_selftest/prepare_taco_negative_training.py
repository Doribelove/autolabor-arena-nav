#!/usr/bin/env python3
"""Append reviewed non-target scenes with explicit partial supervision."""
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
    parser.add_argument('--review', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    base = args.base_data.resolve()
    review = json.loads(args.review.read_bytes())
    audit_path = args.review.parent / 'audit.json'
    audit = json.loads(audit_path.read_bytes())
    source_path = args.review.parent / 'manifest.json'
    source = json.loads(source_path.read_bytes())
    if not review['review_complete'] or review['audit_sha256'] != sha(audit_path) or audit['manifest_sha256'] != sha(source_path):
        raise ValueError('Completed source review/audit identity differs')
    if audit['base_manifest_sha256'] != sha(base / 'manifest.json') or source['base_manifest_sha256'] != sha(base / 'manifest.json'):
        raise ValueError('Audited base data changed')
    eligible = {row['review_id']: row for row in audit['records'] if row.get('eligible_for_review')}
    decisions = {row['review_id']: row for row in review['decisions']}
    if set(eligible) != set(decisions) or len(decisions) != len(review['decisions']):
        raise ValueError('Every eligible source photo needs one explicit decision')
    chosen = []
    for key, decision in decisions.items():
        row = eligible[key]
        if decision['sha256'] != row['canonical_sha256'] or decision['image_id'] != row['image_id']:
            raise ValueError('Reviewed source identity differs')
        if decision['decision'] not in ['accept', 'exclude']:
            raise ValueError('Expected explicit admission decision')
        if decision['decision'] == 'accept':
            if sha(row['canonical_path']) != row['canonical_sha256'] or any(a['category_id'] in [4, 5, 30, 31, 32, 33, 58, 59] for a in row['author_annotations']):
                raise ValueError('Invalid source pixels or task-positive/ambiguous author object')
            chosen.append(row)
    if not chosen:
        raise ValueError('No reviewed negative source photos')
    train = json.loads((base / 'instances_train.json').read_bytes())
    train_groups = {row['group'] for row in train['images'] if row['source'] == 'taco'}
    if any(row['group'] not in train_groups for row in chosen):
        raise ValueError('Source group is not an existing train batch')
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    (output / 'images').mkdir()
    (output / 'resized896').mkdir()
    files = {row['file_name'] for row in train['images']}
    preserved = {}
    for split in ['val', 'test', 'external_val', 'external_test']:
        name = 'instances_' + split + '.json'
        raw = (base / name).read_bytes()
        (output / name).write_bytes(raw)
        preserved[name] = sha(output / name)
        files.update(row['file_name'] for row in json.loads(raw)['images'])
    for name in sorted(files):
        os.link(base / name, output / name)
    for path in (base / 'resized896').glob('*.png'):
        os.link(path, output / 'resized896' / path.name)
    next_image = max(row['id'] for row in train['images']) + 1
    records = []
    for row in sorted(chosen, key=lambda row: row['image_id']):
        name = 'images/taco_natural_negative_%04d.png' % row['image_id']
        os.link(row['canonical_path'], output / name)
        train['images'].append(dict(id=next_image, file_name=name, width=row['width'], height=row['height'],
            supervised_classes=[0, 1, 4], source='taco_natural_negative', group=row['group']))
        records.append(dict(file_name=name, sha256=row['canonical_sha256'], original_image_id=row['image_id'],
            original_file_name=row['file_name'], raw_sha256=row['raw_sha256'], source_url=row['url'],
            group=row['group'], author_annotations=row['author_annotations']))
        next_image += 1
    (output / 'instances_train.json').write_text(json.dumps(train))
    (output / 'preparation_source.py').write_bytes(Path(__file__).read_bytes())
    report = dict(training_eligible=True, base_data=str(base), base_manifest_sha256=sha(base / 'manifest.json'),
        source_manifest=str(source_path.resolve()), source_manifest_sha256=sha(source_path),
        audit_sha256=sha(audit_path), review=str(args.review.resolve()), review_sha256=sha(args.review),
        total_train_images=len(train['images']), total_train_objects=len(train['annotations']), added_images=len(records),
        added_positive_task_objects=0, known_negative_classes=[0, 1, 4],
        source_group_counts=dict(collections.Counter(row['group'] for row in records)),
        preserved_split_sha256=preserved, records=records, classes=[row['name'] for row in train['categories']],
        supervision='Only cigarette/paper/plastic-bottle absence is supervised in new scenes. Leaf/stone/person remain unknown. Author non-target boxes are provenance, not additional navigation classes or invented target boxes.',
        annotation_kind='Original fully annotated TACO task-absence selection plus Codex visual screening. Not independent vehicle truth or proof of hidden/small-object absence.',
        evaluation_scope='Existing train batches only;128 identity-screened photos,113 admitted/15uncertain excluded. All four fixed evaluation files retained byte-for-byte. D4 screening does not prove physical scene independence.',
        script_sha256=sha(__file__))
    (output / 'manifest.json').write_text(json.dumps(report, indent=2))
    print(json.dumps({key: report[key] for key in ['total_train_images', 'total_train_objects', 'added_images', 'known_negative_classes']}))


if __name__ == '__main__':
    main()
