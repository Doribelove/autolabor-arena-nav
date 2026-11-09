#!/usr/bin/env python3
"""Append reviewed image-classification regions to train-only ROI examples.

Existing detection annotations are copied byte-for-byte. New whole-image
regions belong only to the classifier manifest and are not object GT boxes.
"""
import argparse
import collections
import copy
import hashlib
import json
import os
from pathlib import Path


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--base-manifest', type=Path, required=True)
    parser.add_argument('--review', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    base = json.loads(args.base_manifest.read_bytes())
    audit_path, decision_path = args.review / 'audit.json', args.review / 'task_review.json'
    audit, decisions = json.loads(audit_path.read_bytes()), json.loads(decision_path.read_bytes())
    if not base['training_eligible'] or not decisions['review_complete'] or decisions['audit_sha256'] != sha(audit_path):
        raise ValueError('Need completed source-identity and visual task review')
    candidates = {row['review_id']: row for row in audit['records'] if row['eligible_for_review']}
    choices = decisions['records']
    if {row['review_id'] for row in choices} != set(candidates) or len(choices) != len(candidates):
        raise ValueError('Every review candidate requires one explicit decision')
    source_data = Path(base['data'])
    if sha(source_data / 'manifest.json') != base['data_manifest_sha256']:
        raise ValueError('Base object data changed')
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    data = output / 'data'
    data.mkdir()
    os.symlink(str((source_data / 'images').resolve()), str(data / 'images'))
    for name in ['instances_train.json', *base['protected_split_sha256']]:
        destination = data / name
        os.link(source_data / name, destination)
        expected = base['protected_split_sha256'].get(name, base['training_annotations_sha256'])
        if sha(destination) != expected:
            raise ValueError('Detection annotations changed')
    records, additions = copy.deepcopy(base['records']), []
    for decision in choices:
        row = candidates[decision['review_id']]
        if decision['source_sha256'] != row['sha256'] or not decision['reason']:
            raise ValueError('Missing source identity or review reason')
        if not decision['accept']:
            continue
        path = Path(row['source_path'])
        if sha(path) != row['sha256'] or row['proposed_split'] != 'train':
            raise ValueError('Accepted source pixels or role changed')
        target = 1 if row['category'] == 'Paper' else 2
        if decision['target'] != target:
            raise ValueError('Expected explicit dominant-material task mapping')
        relative = Path('material_regions') / row['category'] / path.name
        destination = data / relative
        destination.parent.mkdir(parents=True, exist_ok=True)
        os.link(path, destination)
        record = dict(file_name=str(relative), sha256=row['sha256'], width=row['width'], height=row['height'],
            bbox_xyxy=[0., 0., float(row['width']), float(row['height'])], target=target,
            source='realwaste_material_region', group=row['group'],
            region_kind='whole_image_classification', gt_object_box=False,
            provenance=dict(kind='original_author_image_level_material_label', source_class=row['category'],
                source_commit=audit['source_commit'], source_path=row['source_path'],
                review_id=row['review_id'], review_reason=decision['reason'],
                scope='Dominant-material crop region for internal3class classifier only. Not an individual object localization label.'))
        records.append(record)
        additions.append(record)
    if not additions:
        raise ValueError('No reviewed material regions accepted')
    data_report = dict(base_data=str(source_data.resolve()), base_manifest_sha256=base['data_manifest_sha256'],
        detection_train_annotations_sha256=sha(data / 'instances_train.json'),
        protected_split_sha256=base['protected_split_sha256'], material_region_files=[dict(file_name=row['file_name'],
            sha256=row['sha256'], target=row['target'], annotation_type=row['region_kind']) for row in additions],
        source_audit_sha256=sha(audit_path), source_review_sha256=sha(decision_path),
        scope='Original FCOS annotations unchanged. New image-level training regions exist only in outer classifier records.')
    (data / 'manifest.json').write_text(json.dumps(data_report, indent=2))
    report = dict(base, records=records, data=str(data), data_manifest_sha256=sha(data / 'manifest.json'),
        base_refiner_manifest=str(args.base_manifest.resolve()), base_refiner_manifest_sha256=sha(args.base_manifest),
        target_counts=dict(collections.Counter(str(row['target']) for row in records)),
        source_counts=dict(collections.Counter(row['source'] for row in records)),
        added_material_regions=len(additions), source_review=str(decision_path.resolve()), source_review_sha256=sha(decision_path),
        annotation_scope='Mixed training regions: original known object GTs plus explicitly flagged whole-image author material classes. New regions are not object GT boxes or metric truth.',
        source_license='RealWaste author source CC BY-NC-SA4.0; source and attribution retained in review_download.json.',
        preparation_source_sha256=sha(__file__), training_eligible=True)
    (output / 'manifest.json').write_text(json.dumps(report, indent=2))
    if records[:len(base['records'])] != base['records']:
        raise ValueError('Old object records changed')
    (output / 'preparation_source.py').write_bytes(Path(__file__).read_bytes())
    print(json.dumps(dict(training_regions=len(records), added_material_regions=len(additions),
        target_counts=report['target_counts'], manifest_sha256=sha(output / 'manifest.json'))), flush=True)


if __name__ == '__main__':
    main()
