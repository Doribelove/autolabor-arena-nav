#!/usr/bin/env python3
"""Append explicit visual training labels on original cigarette photographs.

Author photographs are unannotated. New boxes are Codex-authored training
labels with whole-frame/crop review, never independent evaluation ground truth.
"""
import argparse
import collections
import copy
import hashlib
import json
import os
from pathlib import Path

import numpy as np
from PIL import Image


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--base-data', type=Path, required=True)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--identity-audit', type=Path, required=True)
    parser.add_argument('--base-refiner-manifest', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    base, source = args.base_data.resolve(), args.source.resolve()
    source_manifest = source / 'review_download.json'
    audit = json.loads(args.identity_audit.read_bytes())
    review_path = source / 'manual_review.json'
    review = json.loads(review_path.read_bytes())
    draft = json.loads((source / 'manual_draft.json').read_bytes())
    plan = json.loads((source / 'region_split_plan.json').read_bytes())
    if (audit['source_manifest_sha256'] != sha(source_manifest)
            or audit['base_manifest_sha256'] != sha(base / 'manifest.json')
            or not review['review_complete'] or plan['role'] != 'train'
            or review['source_plan_sha256'] != sha(source / 'region_split_plan.json')
            or review['draft_sha256'] != sha(source / 'manual_draft.json')):
        raise ValueError('Source roles, identity audit or explicit annotation review changed')
    for page in review['full_frame_pages'] + review['native_crop_pages']:
        if sha(source / page['file_name']) != page['sha256']:
            raise ValueError('Reviewed pixel page changed')
    eligible = {row['file_name']: row for row in audit['records'] if row['eligible_for_review']}
    draft_rows = {row['draft_id']: row for row in draft['records']}
    if len(review['records']) != len(draft_rows) or {row['draft_id'] for row in review['records']} != set(draft_rows):
        raise ValueError('Every first-pass object needs one native-crop decision')
    accepted = collections.defaultdict(list)
    for decision in review['records']:
        original = draft_rows[decision['draft_id']]
        if decision['source_sha256'] != original['source_sha256'] or decision['bbox_xyxy'] != original['bbox_xyxy']:
            raise ValueError('Reviewed coordinates/source differ from explicit draft')
        if not decision['accept']:
            continue
        if decision['file_name'] in review['excluded_source_photos'] or decision['target'] != 0:
            raise ValueError('Excluded scene or wrong task class')
        row = eligible[decision['file_name']]
        if row['group'] != plan['group'] or row['sha256'] != decision['source_sha256'] or sha(source / row['file_name']) != row['sha256']:
            raise ValueError('Accepted training source identity or group changed')
        box = np.asarray(decision['bbox_xyxy'])
        if (box.shape != (4,) or not np.isfinite(box).all() or box[0] < 0 or box[1] < 0
                or box[2] > row['width'] or box[3] > row['height'] or box[2] <= box[0] or box[3] <= box[1]):
            raise ValueError('Invalid original-pixel reviewed box')
        accepted[row['file_name']].append(decision)
    if not accepted:
        raise ValueError('No reviewed, identity-screened training boxes')
    refiner = json.loads(args.base_refiner_manifest.read_bytes())
    original_roi_data = Path(refiner['data'])
    if not refiner['training_eligible'] or sha(original_roi_data / 'manifest.json') != refiner['data_manifest_sha256']:
        raise ValueError('Original classifier data changed')
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    (output / 'images').mkdir()
    (output / 'resized896').mkdir()
    for path in (base / 'images').iterdir():
        if path.is_file():
            os.link(path.resolve(), output / 'images' / path.name)
    for path in (base / 'resized896').iterdir():
        if path.is_file():
            os.link(path.resolve(), output / 'resized896' / path.name)
    protected = {}
    for name, digest in refiner['protected_split_sha256'].items():
        if sha(base / name) != digest:
            raise ValueError('Protected evaluation identity changed')
        os.link(base / name, output / name)
        protected[name] = digest
    train = json.loads((base / 'instances_train.json').read_bytes())
    original_images, original_annotations = copy.deepcopy(train['images']), copy.deepcopy(train['annotations'])
    next_image = max(row['id'] for row in train['images']) + 1
    next_annotation = max(row['id'] for row in train['annotations']) + 1
    new_records, new_roi_records = [], []
    for name, decisions in sorted(accepted.items()):
        row = eligible[name]
        stem = Path(name).stem
        if not stem.startswith('review_'):
            raise ValueError('Unexpected original photo name')
        file_name = 'images/hasegawa_' + stem[len('review_'):] + '.png'
        with Image.open(source / name) as original:
            image = original.convert('RGB')
            if image.size != (row['width'], row['height']):
                raise ValueError('Source native coordinate geometry differs')
            expected = np.asarray(image).copy()
            image.save(output / file_name)
        with Image.open(output / file_name) as restored:
            np.testing.assert_array_equal(np.asarray(restored.convert('RGB')), expected)
        digest = sha(output / file_name)
        train['images'].append(dict(id=next_image, file_name=file_name, width=row['width'], height=row['height'],
            supervised_classes=[0], source='hasegawa_manual', group=plan['group']))
        for decision in decisions:
            x, y, right, bottom = decision['bbox_xyxy']
            train['annotations'].append(dict(id=next_annotation, image_id=next_image, category_id=1,
                bbox=[x, y, right - x, bottom - y], area=(right - x) * (bottom - y), iscrowd=0,
                annotation_kind='codex_visual_training_box', source_review_draft_id=decision['draft_id']))
            new_roi_records.append(dict(file_name=file_name, sha256=digest, width=row['width'], height=row['height'],
                bbox_xyxy=decision['bbox_xyxy'], target=0, source='hasegawa_manual', group=plan['group'],
                provenance=dict(kind='codex_visual_training_box', original_file_name=name, original_sha256=row['sha256'],
                    source_member=row['path'], source_commit=plan['commit'], review_draft_id=decision['draft_id'],
                    review_reason=decision['reason'], independent_human_ground_truth=False)))
            next_annotation += 1
        new_records.append(dict(file_name=file_name, sha256=digest, source_file_name=name,
            source_sha256=row['sha256'], source_member=row['path'], group=plan['group'], boxes=[r['bbox_xyxy'] for r in decisions],
            decoded_rgb_sha256=hashlib.sha256(expected.tobytes()).hexdigest(), annotation_kind='codex_visual_training_boxes',
            only_supervised_class=0))
        next_image += 1
    (output / 'instances_train.json').write_text(json.dumps(train))
    assert train['images'][:len(original_images)] == original_images
    assert train['annotations'][:len(original_annotations)] == original_annotations
    # Material-classification pixels remain available for the optional ROI head.
    for name in {row['file_name'] for row in refiner['records']}:
        dest = output / name
        if not dest.exists():
            dest.parent.mkdir(parents=True, exist_ok=True)
            os.link((original_roi_data / name).resolve(), dest)
    manifest = dict(training_eligible=True, base_data=str(base), base_manifest_sha256=sha(base / 'manifest.json'),
        source_repository=plan['repository'], source_commit=plan['commit'], source_plan_sha256=sha(source / 'region_split_plan.json'),
        source_license='CC0-1.0 per original author dataset card', source_manifest_sha256=sha(source_manifest),
        identity_audit=str(args.identity_audit.resolve()), identity_audit_sha256=sha(args.identity_audit),
        review=str(review_path), review_sha256=sha(review_path), added_train_images=len(new_records),
        added_cigarette_training_boxes=len(new_roi_records), total_train_images=len(train['images']),
        total_train_objects=len(train['annotations']), records=new_records, preserved_split_sha256=protected,
        only_new_supervised_class=0, source_group=plan['group'],
        annotation_scope='Explicit Codex visual training boxes from previously unannotated author photos, whole-frame and native-crop reviewed; not author labels or independent human ground truth. Single walk entirely train-only; nine ambiguous source photos excluded.',
        source_pixel_scope='Raw author JPEG preserved. PNG pixels equal original unrotated decoded RGB used for annotation; no crop or synthesized background.',
        preparation_source_sha256=sha(__file__))
    (output / 'manifest.json').write_text(json.dumps(manifest, indent=2))
    classifier = dict(refiner, data=str(output), data_manifest_sha256=sha(output / 'manifest.json'),
        training_annotations_sha256=sha(output / 'instances_train.json'), records=copy.deepcopy(refiner['records']) + new_roi_records,
        base_refiner_manifest=str(args.base_refiner_manifest.resolve()), base_refiner_manifest_sha256=sha(args.base_refiner_manifest),
        added_cigarette_training_boxes=len(new_roi_records), source_review_sha256=sha(review_path),
        source_counts=dict(collections.Counter(row['source'] for row in refiner['records'] + new_roi_records)),
        target_counts=dict(collections.Counter(str(row['target']) for row in refiner['records'] + new_roi_records)),
        annotation_scope='Original classifier regions exact prefix, plus explicitly Codex-authored cigarette training boxes from single train-only walk.')
    (output / 'refiner_manifest.json').write_text(json.dumps(classifier, indent=2))
    (output / 'source.py').write_bytes(Path(__file__).read_bytes())
    print(json.dumps({key: manifest[key] for key in ['added_train_images', 'added_cigarette_training_boxes', 'total_train_images', 'total_train_objects']}), flush=True)


if __name__ == '__main__':
    main()
