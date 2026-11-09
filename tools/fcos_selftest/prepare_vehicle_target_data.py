#!/usr/bin/env python3
"""Import supplied single-class scene splits without changing source labels."""
import argparse
import collections
import copy
import hashlib
import json
import math
import os
from pathlib import Path

from PIL import Image, ImageOps

ROOT = Path(__file__).resolve().parents[2]
CLASSES = ['cigarette', 'paper', 'leaf', 'stone', 'bottle', 'person']
PACKAGES = [('烟头', 0, 'cigarette_butt'), ('纸屑', 1, 'paper'),
            ('落叶', 2, 'leaf'), ('碎石', 3, 'stone'), ('水瓶', 4, 'bottle')]


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def read(path):
    return json.loads(Path(path).read_text(encoding='utf-8-sig'))


def write(path, value):
    Path(path).write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n')


def link(source, destination):
    destination.parent.mkdir(parents=True, exist_ok=True)
    try:
        os.link(str(source), str(destination))
    except OSError:
        destination.symlink_to(source.resolve())


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--base', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    source, base, out = args.source.resolve(), args.base.resolve(), args.output.resolve()
    baseline = read(base / 'manifest.json')
    if not baseline['training_eligible'] or (base / 'REVOCATION.json').exists():
        raise ValueError('Expected retained eligible source training data')
    protected = {name: sha(base / name) for name in ['instances_val.json', 'instances_test.json',
                                                   'instances_external_val.json', 'instances_external_test.json']}
    original = read(base / 'instances_train.json')
    original_val = read(base / 'instances_val.json')
    categories = original['categories']
    packages, heldout, seals = [], [], {}
    for prefix, category, category_name in PACKAGES:
        found = [p for p in source.iterdir() if p.is_dir() and p.name.startswith(prefix + '_标注数据集_')]
        if len(found) != 1:
            raise ValueError('Expected one supplied package for ' + prefix)
        package = found[0]
        records = read(package / 'metadata/manifest.json')
        # Test metadata is used only for byte identity and split isolation.
        # Test annotation files are hashed, never parsed for training/evaluation.
        for row in records:
            if row['split'] == 'test':
                path = package / row['output_image']
                if sha(path) != row['sha256']:
                    raise ValueError('Supplied held-out image bytes changed')
                heldout.append(dict(package=package.name, category=CLASSES[category],
                                    scene_group=row['scene_group'], split='test',
                                    path=str(path), sha256=row['sha256']))
        for name in ['metadata/manifest.json', 'metadata/split_plan.json', 'annotations/instances_test.json']:
            path = package / name
            if path.exists():
                seals[str(path)] = sha(path)
        packages.append((package, category, category_name, records))
    used = {row['sha256']: 'test' for row in heldout}
    new = {split: dict(images=[], annotations=[], categories=categories) for split in ['train', 'val']}
    records, groups = [], collections.defaultdict(set)
    for package, category, category_name, metadata in packages:
        index = {row['output_image']: row for row in metadata if row['split'] in ['train', 'val']}
        for split in ['val', 'train']:
            path = package / ('annotations/instances_' + split + '.json')
            doc = read(path)
            seals[str(path)] = sha(path)
            if doc['categories'][0]['name'] != category_name or len(doc['categories']) != 1:
                raise ValueError('Unexpected local single-class mapping')
            annotations = collections.defaultdict(list)
            for annotation in doc['annotations']:
                if annotation['category_id'] != 1:
                    raise ValueError('Unexpected source category id')
                annotations[annotation['image_id']].append(annotation)
            for image in doc['images']:
                source_name = 'images/' + image['file_name']
                meta = index[source_name]
                path = package / source_name
                digest = sha(path)
                if digest != meta['sha256'] or meta['split'] != split or image['scene_group'] != meta['scene_group']:
                    raise ValueError('Source image/split/scene identity differs')
                if digest in used:
                    raise ValueError('Duplicate image across supplied package/splits: ' + str(path))
                used[digest] = split
                with Image.open(path) as picture:
                    if picture.size != (image['width'], image['height']) or picture.getexif().get(274, 1) not in [0, 1]:
                        raise ValueError('Image dimensions/orientation require explicit conversion')
                    picture.verify()
                scene = package.name + ':' + meta['scene_group']
                groups[scene].add(split)
                dest_name = 'images/vehicle_' + CLASSES[category] + '_' + digest[:20] + '.jpg'
                value = dict(id=len(new[split]['images']) + 1, file_name=dest_name,
                             width=image['width'], height=image['height'], source='vehicle_20261108_' + CLASSES[category],
                             source_domain='vehicle_20261108', group=scene, scene_group=meta['scene_group'],
                             supervised_classes=[category], sha256=digest, supplied_split=split)
                new[split]['images'].append(value)
                source_annotations = annotations[image['id']]
                label = package / source_name.replace('images/', 'labels/', 1)
                yolo = [list(map(float, line.split())) for line in label.with_suffix('.txt').read_text().splitlines() if line.strip()]
                if len(yolo) != len(source_annotations) or len(yolo) != meta['bbox_count']:
                    raise ValueError('Source COCO/YOLO/object-count mismatch')
                for annotation, normalized in zip(source_annotations, yolo):
                    x, y, width, height = annotation['bbox']
                    if (not all(math.isfinite(v) for v in [x, y, width, height]) or min(width, height) <= 0
                            or x < -.01 or y < -.01 or x + width > image['width'] + .01 or y + height > image['height'] + .01):
                        raise ValueError('Invalid original object box')
                    expected = [0, (x + width / 2) / image['width'], (y + height / 2) / image['height'],
                                width / image['width'], height / image['height']]
                    if len(normalized) != 5 or max(abs(a-b) for a, b in zip(expected, normalized)) > 2e-6:
                        raise ValueError('COCO and YOLO geometry differ')
                    item = copy.deepcopy(annotation)
                    item.update(id=len(new[split]['annotations']) + 1, image_id=value['id'], category_id=category + 1,
                                source_annotation_id=annotation['id'], source_package=package.name)
                    new[split]['annotations'].append(item)
                records.append(dict(file_name=dest_name, source_image=str(path), image_sha256=digest,
                                    category=category, split=split, group=scene, boxes=len(source_annotations)))
    if any(len(splits) > 1 for splits in groups.values()):
        raise ValueError('A supplied capture group crosses train/validation')
    new_hashes = set(used)
    for image in original['images'] + original_val['images']:
        if sha(base / image['file_name']) in new_hashes:
            raise ValueError('Supplied image duplicates an original train/validation image')
    out.mkdir(parents=True, exist_ok=False)
    old_files = {row['file_name'] for row in original['images'] + original_val['images']}
    for name in sorted(old_files):
        link(base / name, out / name)
    for record in records:
        link(Path(record['source_image']), out / record['file_name'])
    merged = copy.deepcopy(original)
    image_offset = max(row['id'] for row in merged['images'])
    annotation_offset = max(row['id'] for row in merged['annotations'])
    for image in new['train']['images']:
        merged['images'].append(dict(image, id=image['id'] + image_offset))
    for annotation in new['train']['annotations']:
        merged['annotations'].append(dict(annotation, id=annotation['id'] + annotation_offset,
                                         image_id=annotation['image_id'] + image_offset))
    write(out / 'instances_train.json', merged)
    for name in protected:
        (out / name).write_bytes((base / name).read_bytes())
    write(out / 'instances_vehicle_val.json', new['val'])
    write(out / 'instances_vehicle_train.json', new['train'])
    write(out / 'sealed_vehicle_test_inventory.json', heldout)
    (out / 'source.py').write_bytes(Path(__file__).read_bytes())
    counts = {split: dict(images=len(doc['images']), objects=len(doc['annotations']),
                         objects_per_class=dict(collections.Counter(CLASSES[a['category_id']-1] for a in doc['annotations'])))
              for split, doc in new.items()}
    manifest = dict(training_eligible=True, source_directory=str(source), base_directory=str(base),
                    base_manifest_sha256=sha(base / 'manifest.json'), preserved_split_sha256=protected,
                    source_files_sha256=seals, source_annotation_provenance='User-supplied labeled packages; their README records AI visual annotation/review. Original labels unchanged; not independent human vehicle GT.',
                    target_physical_objects_known=True, supplied_scene_splits_preserved=True,
                    cross_class_scene_scope='Scene groups are supplied per class. Different classes may share broad locations; no claim of globally unseen physical locations.',
                    classes=CLASSES, person_is_trash=False, new_counts=counts, heldout_new_test_images=len(heldout),
                    total_training_images=len(merged['images']), total_training_objects=len(merged['annotations']),
                    records=records, source_sha256=sha(__file__), train_annotations_sha256=sha(out / 'instances_train.json'),
                    vehicle_val_annotations_sha256=sha(out / 'instances_vehicle_val.json'),
                    scope='Target-object adaptation train split only plus retained original replay. Vehicle validation separate from unchanged public validation; original and supplied final tests not scored or optimized.')
    write(out / 'manifest.json', manifest)
    print(json.dumps({k:v for k,v in manifest.items() if k in ['training_eligible','new_counts','heldout_new_test_images','total_training_images','total_training_objects']}, ensure_ascii=False), flush=True)


if __name__ == '__main__':
    main()
