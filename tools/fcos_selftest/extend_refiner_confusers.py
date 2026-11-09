#!/usr/bin/env python3
"""Add author-labeled non-focus objects from existing training parents only."""
import argparse
import collections
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

from prepare_refiner_objects import intersect, sha


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--base-manifest', type=Path, required=True)
    parser.add_argument('--hard-crop-data', type=Path, required=True)
    parser.add_argument('--road-manifest', type=Path, required=True)
    parser.add_argument('--max-per-category', type=int, default=16)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.max_per_category < 1:
        raise ValueError('Expected a positive category cap')
    base = json.loads(args.base_manifest.read_bytes())
    data = Path(base['data'])
    if sha(data / 'manifest.json') != base['data_manifest_sha256']:
        raise ValueError('Canonical training source changed')
    doc = json.loads((data / 'instances_train.json').read_bytes())
    images = {row['id']: row for row in doc['images']}
    focus = collections.defaultdict(list)
    for annotation in doc['annotations']:
        if annotation['category_id'] not in [1, 2]:
            continue
        x, y, w, h = annotation['bbox']
        focus[annotation['image_id']].append([x, y, x + w, y + h])
    candidates, rejected, source_hashes = collections.defaultdict(list), collections.Counter(), {}
    already = {(row['provenance'].get('original_image_id'), row['provenance'].get('original_annotation_id'))
               for row in base['records'] if row['provenance']['kind'] == 'reviewed_author_non_focus_object'}

    def candidate(row, box, name, provenance):
        x, y, right, bottom = map(float, box)
        if not 0 <= x < right <= row['width'] or not 0 <= y < bottom <= row['height']:
            raise ValueError('Original non-focus box has invalid geometry')
        if min(right - x, bottom - y) < 2 or max(right - x, bottom - y) < 8:
            rejected['too_few_native_pixels'] += 1
            return
        if any(intersect(box, positive) > 0 for positive in focus[row['id']]):
            rejected['intersects_known_focus_box'] += 1
            return
        path = data / row['file_name']
        candidates[name].append(dict(file_name=row['file_name'], sha256=sha(path),
            width=row['width'], height=row['height'], bbox_xyxy=list(map(float, box)),
            target=2, source=row['source'], group=row['group'], provenance=provenance))

    hard_manifest = json.loads((args.hard_crop_data / 'manifest.json').read_bytes())
    taco_parents = {int(Path(row['file_name']).stem.split('_')[1]): row
                    for row in doc['images'] if row['source'] == 'taco'}
    annotations, original_images, categories = {}, {}, {}
    for source in hard_manifest['sources']:
        path = Path(source['path'])
        if sha(path) != source['sha256']:
            raise ValueError('Original TACO author labels changed')
        source_hashes[str(path)] = source['sha256']
        raw = json.loads(path.read_bytes())
        categories.update({row['id']: row['name'] for row in raw['categories']})
        for row in raw['images']:
            if row['id'] in taco_parents:
                original_images[row['id']] = row
        for annotation in raw['annotations']:
            if annotation['image_id'] not in taco_parents:
                continue
            previous = annotations.get(annotation['id'])
            if previous and any(previous[key] != annotation[key] for key in ['image_id', 'category_id', 'bbox']):
                raise ValueError('Conflicting source annotation exports')
            annotations[annotation['id']] = annotation
    for annotation in annotations.values():
        category = annotation['category_id']
        if category in [4, 5, 30, 31, 32, 33, 58, 59]:
            continue  # Already-present task objects, or ambiguous unlabeled litter.
        identity = annotation['image_id'], annotation['id']
        if identity in already:
            rejected['already_reviewed_as_crop'] += 1
            continue
        row = taco_parents[annotation['image_id']]
        original = original_images[annotation['image_id']]
        if (original['width'], original['height']) != (row['width'], row['height']):
            raise ValueError('TACO author/native training dimensions differ')
        x, y, w, h = annotation['bbox']
        name = 'TACO:' + categories[category]
        candidate(row, [x, y, x + w, y + h], name, dict(kind='original_author_non_focus_object',
            category=name, original_image_id=annotation['image_id'], original_annotation_id=annotation['id']))

    road = json.loads(args.road_manifest.read_bytes())
    road_parents = {row['file_name']: row for row in doc['images'] if row['source'] == 'roadfull'}
    for record in road['added_records']:
        if record['file_name'] not in road_parents:
            continue  # Never open XML or pixels for Road validation/test parents.
        if record['split'] != 'train' or record['original_split'] != 'train':
            raise ValueError('A Road held-out parent entered the source list')
        row = road_parents[record['file_name']]
        path = Path(record['source_path']).with_suffix('.xml')
        if sha(path) != record['annotation_sha256'] or sha(data / row['file_name']) != record['sha256']:
            raise ValueError('Road training source identity changed')
        source_hashes[str(path)] = record['annotation_sha256']
        xml = ET.parse(path).getroot()
        if (int(xml.findtext('size/width')), int(xml.findtext('size/height'))) != (row['width'], row['height']):
            raise ValueError('Road author/native training dimensions differ')
        for index, obj in enumerate(xml.findall('object')):
            name = obj.findtext('name')
            if name in ['Cigarette End', 'Tissue', 'Leaf', 'Bottle']:
                continue
            if not name or 'unknown' in name.lower() or 'unlabel' in name.lower():
                rejected['unknown_author_category'] += 1
                continue
            bounds = obj.find('bndbox')
            x, y, right, bottom = [float(bounds.findtext(key)) for key in ['xmin', 'ymin', 'xmax', 'ymax']]
            candidate(row, [x - 1, y - 1, right, bottom], 'Road:' + name,
                dict(kind='original_author_non_focus_object', category='Road:' + name,
                    original_annotation_path=str(path), original_object_index=index))

    selected, per_parent = [], collections.Counter()
    for name in sorted(candidates, key=lambda name: (len(candidates[name]), name)):
        ordered = sorted(candidates[name], key=lambda row: hashlib.sha256(
            json.dumps([row['sha256'], row['bbox_xyxy'], row['provenance']], sort_keys=True).encode()).hexdigest())
        count = 0
        for row in ordered:
            if count >= args.max_per_category:
                rejected['category_cap'] += 1
                continue
            if per_parent[row['file_name']] >= 3:
                rejected['parent_cap'] += 1
                continue
            selected.append(row)
            per_parent[row['file_name']] += 1
            count += 1
    if not selected:
        raise ValueError('No new train-only author confusers')
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    report = dict(base, records=base['records'] + selected,
        base_refiner_manifest=str(args.base_manifest.resolve()), base_refiner_manifest_sha256=sha(args.base_manifest),
        added_confusers=len(selected), added_category_counts=dict(collections.Counter(row['provenance']['category'] for row in selected)),
        target_counts=dict(collections.Counter(str(row['target']) for row in base['records'] + selected)),
        source_counts=dict(collections.Counter(row['source'] for row in base['records'] + selected)),
        extension_rejected=dict(rejected), extension_source_annotation_sha256=source_hashes,
        extension_scope='Original author-labeled non-focus objects in already-declared train parents. Same task taxonomy, category16/parent3 caps. No newly labeled background, held-out source parent, model pseudo-label, or exhaustive visual-quality certification.',
        extension_script_sha256=sha(__file__))
    (output / 'manifest.json').write_text(json.dumps(report, indent=2))
    (output / 'extension_source.py').write_bytes(Path(__file__).read_bytes())
    print(json.dumps({key: report[key] for key in ['added_confusers', 'added_category_counts', 'target_counts', 'extension_rejected']}))


if __name__ == '__main__':
    main()
