#!/usr/bin/env python3
"""Append reviewed mined negatives to classifier records, preserving FCOS GT."""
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
    audit_path = args.review.parent / 'audit.json'
    audit, review = json.loads(audit_path.read_bytes()), json.loads(args.review.read_bytes())
    if not base['training_eligible'] or not review['review_complete'] or review['audit_sha256'] != sha(audit_path):
        raise ValueError('Finalized original regions and explicit crop review required')
    rows = {row['review_id']: row for row in audit['records']}
    if len(rows) != len(audit['records']) or len(review['records']) != len(rows) or {row['review_id'] for row in review['records']} != set(rows):
        raise ValueError('Every mined candidate requires one explicit decision')
    for page in review['pages_viewed']:
        if sha(args.review.parent / page['file_name']) != page['sha256']:
            raise ValueError('Reviewed crop page changed')
    source, negative_source = Path(base['data']), Path(audit['data'])
    if sha(source / 'manifest.json') != base['data_manifest_sha256'] or sha(negative_source / 'manifest.json') != audit['data_manifest_sha256']:
        raise ValueError('Original training data changed')
    if audit['protected_split_sha256'] != base['protected_split_sha256']:
        raise ValueError('Training sources have different protected evaluation identities')
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    data = output / 'data'
    data.mkdir()
    for name, digest in {'instances_train.json': base['training_annotations_sha256'], **base['protected_split_sha256']}.items():
        if sha(source / name) != digest:
            raise ValueError('Original FCOS annotations changed')
        os.link(source / name, data / name)
    (data / 'images').mkdir()
    # Link existing pixels without reading or inspecting sealed evaluation labels.
    for path in (source / 'images').iterdir():
        if path.is_file():
            os.link(path.resolve(), data / 'images' / path.name)
    for name in {row['file_name'] for row in base['records']}:
        dest = data / name
        if not dest.exists():
            dest.parent.mkdir(parents=True, exist_ok=True)
            os.link((source / name).resolve(), dest)
    records, additions = copy.deepcopy(base['records']), []
    decisions = {}
    for decision in review['records']:
        key = decision['review_id']
        if key in decisions:
            raise ValueError('Duplicate crop decision')
        decisions[key] = decision
        row = rows[key]
        if row['sha256'] != decision['source_sha256'] or not decision['reason']:
            raise ValueError('Missing review source identity/reason')
        if not decision['accept']:
            continue
        if decision['target'] != 2 or row['target'] != 2 or row['gt_object_box']:
            raise ValueError('Mined regions are classifier-only other examples')
        path = negative_source / row['file_name']
        if sha(path) != row['sha256']:
            raise ValueError('Accepted source image changed')
        dest = data / row['file_name']
        if not dest.exists():
            os.link(path, dest)
        record = copy.deepcopy(row)
        record['provenance']['crop_review_id'] = key
        record['provenance']['crop_review_reason'] = decision['reason']
        record['provenance']['proposal_mining_checkpoint_sha256'] = audit['checkpoint_sha256']
        additions.append(record)
        records.append(record)
    if not additions:
        raise ValueError('No confirmed classifier negatives')
    inner = dict(base_data=str(source.resolve()), base_manifest_sha256=base['data_manifest_sha256'],
        detection_train_annotations_sha256=sha(data / 'instances_train.json'),
        protected_split_sha256=base['protected_split_sha256'],
        classifier_negative_regions=[dict(file_name=row['file_name'], sha256=row['sha256'], bbox_xyxy=row['bbox_xyxy'], target=2) for row in additions],
        source_audit_sha256=sha(audit_path), source_review_sha256=sha(args.review),
        scope='Original FCOS GT unchanged. Predicted coordinates only select known-absence classification regions; no object GT boxes added.')
    (data / 'manifest.json').write_text(json.dumps(inner, indent=2))
    report = dict(base, data=str(data), data_manifest_sha256=sha(data / 'manifest.json'), records=records,
        base_refiner_manifest=str(args.base_manifest.resolve()), base_refiner_manifest_sha256=sha(args.base_manifest),
        target_counts=dict(collections.Counter(str(row['target']) for row in records)),
        source_counts=dict(collections.Counter(row['source'] for row in records)),
        added_background_regions=len(additions), source_review=str(args.review.resolve()), source_review_sha256=sha(args.review),
        annotation_scope='Original object GT plus flagged material regions and reviewed known-task-absent proposal regions. Mined boxes are not independent object ground truth.',
        preparation_source_sha256=sha(__file__), training_eligible=True)
    (output / 'manifest.json').write_text(json.dumps(report, indent=2))
    (output / 'source.py').write_bytes(Path(__file__).read_bytes())
    assert records[:len(base['records'])] == base['records']
    print(json.dumps(dict(training_regions=len(records), added_background_regions=len(additions), target_counts=report['target_counts'], manifest_sha256=sha(output / 'manifest.json'))), flush=True)


if __name__ == '__main__':
    main()
