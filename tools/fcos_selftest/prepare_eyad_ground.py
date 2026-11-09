#!/usr/bin/env python3
"""Append reviewed source-author cigarette boxes, retaining fixed heldouts."""
import argparse
import copy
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
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    audit_path, review_path = args.review / 'audit.json', args.review / 'task_review.json'
    audit, review = json.loads(audit_path.read_bytes()), json.loads(review_path.read_bytes())
    if (not review['review_complete'] or review['audit_sha256'] != sha(audit_path)
            or audit['data_manifest_sha256'] != sha(args.base_data / 'manifest.json')
            or review['object_crop_review_sha256'] != sha(args.review / 'object_crop_review.json')):
        raise ValueError('Actual source-identity and visual annotation review required')
    for page in review['full_frame_pages'] + review['object_crop_pages']:
        if sha(args.review / page['file']) != page['sha256']:
            raise ValueError('Reviewed training pixels changed')
    candidates = {row['review_id']: row for row in audit['records'] if row['eligible_for_review']}
    if set(candidates) != {row['review_id'] for row in review['records']}:
        raise ValueError('Every source candidate requires one review decision')
    accepted = []
    for decision in review['records']:
        row = candidates[decision['review_id']]
        if decision['source_sha256'] != row['sha256'] or decision['label_sha256'] != row['label_sha256']:
            raise ValueError('Source label/pixel identity differs from visual review')
        if decision['accept']:
            if row['source_roles'] != ['train'] or sha(row['source_path']) != row['sha256'] or sha(row['label_path']) != row['label_sha256']:
                raise ValueError('Accepted source pixels, author annotations or train-only role changed')
            accepted.append(row)
    if not accepted:
        raise ValueError('No reviewed source-author training boxes')
    original = json.loads((args.base_data / 'instances_train.json').read_bytes())
    train = copy.deepcopy(original)
    args.output.mkdir(parents=True, exist_ok=False)
    for directory in ['images', 'resized896']:
        (args.output / directory).mkdir()
        for path in (args.base_data / directory).iterdir():
            if path.is_file():
                os.link(path.resolve(), args.output / directory / path.name)
    protected = audit['protected_split_sha256']
    for name, digest in protected.items():
        if sha(args.base_data / name) != digest:
            raise ValueError('Protected evaluation annotation changed')
        os.link(args.base_data / name, args.output / name)
    next_image = max(row['id'] for row in train['images']) + 1
    next_annotation = max(row['id'] for row in train['annotations']) + 1
    added = []
    for row in accepted:
        name = 'images/eyad_' + row['capture'] + '.jpg'
        os.link(Path(row['source_path']), args.output / name)
        train['images'].append(dict(id=next_image, file_name=name, width=row['width'], height=row['height'],
            supervised_classes=[0], source='eyad_ground', group='eyad_IMG_ground_train_v1'))
        for box in row['boxes_xyxy']:
            x, y, right, bottom = box
            if min(right - x, bottom - y) <= 0 or min(x, y) < 0 or right > row['width'] or bottom > row['height']:
                raise ValueError('Invalid original source-pixel box')
            train['annotations'].append(dict(id=next_annotation, image_id=next_image, category_id=1,
                bbox=[x, y, right - x, bottom - y], area=(right - x) * (bottom - y), iscrowd=0,
                annotation_kind='source_author_yolo_box_or_polygon_aabb', source_review_id=row['review_id']))
            next_annotation += 1
        added.append(dict(file_name=name, sha256=sha(args.output / name), source_path=row['source_path'],
            original_label_path=row['label_path'], original_label_sha256=row['label_sha256'],
            capture=row['capture'], boxes_xyxy=row['boxes_xyxy'], review_id=row['review_id']))
        next_image += 1
    if train['images'][:len(original['images'])] != original['images'] or train['annotations'][:len(original['annotations'])] != original['annotations']:
        raise ValueError('Existing training labels changed')
    (args.output / 'instances_train.json').write_text(json.dumps(train))
    report = dict(training_eligible=True, base_data=str(args.base_data.resolve()),
        base_manifest_sha256=sha(args.base_data / 'manifest.json'), review_sha256=sha(review_path),
        audit_sha256=sha(audit_path), source_archive_sha256=audit['source_archive_sha256'],
        source_url='https://www.kaggle.com/datasets/eyadamin1233/cigarettes-butts-yolov8-dataset',
        source_version=1, source_docs='Original Kaggle metadata lists Other; bundled Roboflow dataset/YAML explicitly state CC BY4.0. All source documents retained in source quarantine.',
        added_train_images=len(added), added_cigarette_training_boxes=sum(len(row['boxes_xyxy']) for row in added),
        total_train_images=len(train['images']), total_train_objects=len(train['annotations']),
        preserved_split_sha256=protected, only_new_supervised_class=0, records=added,
        train_annotations_sha256=sha(args.output / 'instances_train.json'), preparation_source_sha256=sha(__file__),
        scope='Original author cigarette labels after Codex whole-frame/box-crop quality screening,%d train-only captures. Original JPEG bytes/GT coordinates kept. Single source collection entirely train; no existing heldout labels changed. Not independent vehicle GT.' % len(added))
    (args.output / 'manifest.json').write_text(json.dumps(report, indent=2))
    (args.output / 'preparation_source.py').write_bytes(Path(__file__).read_bytes())
    print(json.dumps({key: report[key] for key in ['added_train_images', 'added_cigarette_training_boxes', 'total_train_images', 'total_train_objects']}), flush=True)


if __name__ == '__main__':
    main()
