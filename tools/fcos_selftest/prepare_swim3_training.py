#!/usr/bin/env python3
"""Append reviewed SWiM3 paper frames without changing any evaluation split."""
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
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--base-data', type=Path, required=True)
    parser.add_argument('--review', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    review = json.loads(args.review.read_text())
    audit_path = args.review.parent / 'audit.json'
    audit = json.loads(audit_path.read_text())
    if review['audit_sha256'] != sha(audit_path):
        raise ValueError('Review no longer matches the audited source')
    base = args.base_data.resolve()
    if audit['base_manifest_sha256'] != sha(base / 'manifest.json'):
        raise ValueError('Audited reference data changed')
    source = args.source.resolve()
    if audit['source_manifest_sha256'] != sha(source / 'paper_download_manifest.json'):
        raise ValueError('Downloaded source manifest changed')
    audited = {row['stem']: row for row in audit['files']}
    chosen = []
    for decision in review['decisions']:
        row = audited[decision['stem']]
        if decision['sha256'] != row['sha256']:
            raise ValueError('Reviewed source identity differs')
        if decision['decision'] != 'accept':
            continue
        if not row['accepted_for_review'] or row['split'] != 'train':
            raise ValueError('An excluded or reserved image was selected')
        if row['exif_orientation'] != 1:
            raise ValueError('Orientation must be normalized explicitly')
        path = source / 'reference_labels' / row['member']['path']
        if sha(path) != row['sha256']:
            raise ValueError('Source pixels changed after review')
        chosen.append((row, decision))
    if len({row['stem'] for row, _ in chosen}) != len(chosen):
        raise ValueError('Repeated source image')

    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    (out / 'images').mkdir()
    (out / 'resized896').mkdir()
    train = json.loads((base / 'instances_train.json').read_text())
    existing_names = {row['file_name'] for row in train['images']}
    preserved = {}
    for split in ['val', 'test', 'external_val', 'external_test']:
        name = 'instances_' + split + '.json'
        raw = (base / name).read_bytes()
        (out / name).write_bytes(raw)
        preserved[name] = sha(out / name)
        existing_names.update(row['file_name'] for row in json.loads(raw)['images'])
    for name in sorted(existing_names):
        os.link(base / name, out / name)
    for path in (base / 'resized896').glob('*.png'):
        os.link(path, out / 'resized896' / path.name)
    next_image = max(row['id'] for row in train['images']) + 1
    next_annotation = max(row['id'] for row in train['annotations']) + 1
    records = []
    for row, decision in sorted(chosen, key=lambda item: item[0]['stem']):
        name = 'images/swim3_' + row['stem'] + '.jpg'
        if (out / name).exists():
            raise ValueError('Image path collision')
        os.link(source / 'reference_labels' / row['member']['path'], out / name)
        train['images'].append(dict(id=next_image, file_name=name,
            width=row['width'], height=row['height'], supervised_classes=[1],
            source='swim3', group=decision['review_scene_family']))
        for x0, y0, x1, y1 in row['paper_boxes_px']:
            if not (0 <= x0 < x1 <= row['width'] and 0 <= y0 < y1 <= row['height']):
                raise ValueError('Invalid audited paper geometry')
            width, height = x1 - x0, y1 - y0
            train['annotations'].append(dict(id=next_annotation, image_id=next_image,
                category_id=2, bbox=[x0, y0, width, height], area=width * height,
                iscrowd=0, source='swim3_old_version_paper_class_5'))
            next_annotation += 1
        records.append(dict(file_name=name, source_member=row['member'],
            sha256=row['sha256'], source_capture_identifier=row['capture_filename_identifier'],
            review_scene_family=decision['review_scene_family'],
            paper_objects=len(row['paper_boxes_px'])))
        next_image += 1
    (out / 'instances_train.json').write_text(json.dumps(train))
    manifest = dict(training_eligible=True, base_data=str(base),
        base_manifest_sha256=sha(base / 'manifest.json'),
        review=str(args.review.resolve()), review_sha256=sha(args.review),
        audit_sha256=sha(audit_path), source_commit=review['source_commit'],
        total_train_images=len(train['images']), total_train_objects=len(train['annotations']),
        added_images=len(records), added_paper_objects=sum(r['paper_objects'] for r in records),
        review_scene_counts=dict(collections.Counter(r['review_scene_family'] for r in records)),
        preserved_split_sha256=preserved, records=records,
        classes=[category['name'] for category in train['categories']],
        annotation_kind='Author-provided paper boxes; Codex visual taxonomy/quality review. Not independently human-verified vehicle truth.',
        supervision='Paper class only; other five classes unknown in new source frames.',
        label_scope='Loose sheets, receipts and crumpled paper. Online stock/watermarked images excluded.',
        evaluation_scope='SWiM3 has repeated physical objects/scenes. Its filename-reserved views are not independent evaluation data and are not evaluated here. Original four evaluation JSON files unchanged.',
        script_sha256=sha(__file__))
    (out / 'manifest.json').write_text(json.dumps(manifest, indent=2))
    print(json.dumps({key: manifest[key] for key in ['total_train_images',
        'total_train_objects', 'added_images', 'added_paper_objects', 'review_scene_counts']}))


if __name__ == '__main__':
    main()
