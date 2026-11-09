#!/usr/bin/env python3
"""Quarantine fully annotated non-target TACO photos from train batches only."""
import argparse
import collections
import concurrent.futures
import hashlib
import json
from pathlib import Path
import re
import urllib.request

from PIL import Image, ImageOps

ROOT = Path(__file__).resolve().parents[2]
EXCLUDED = {4, 5, 30, 31, 32, 33, 58, 59}


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--base-data', type=Path, required=True)
    parser.add_argument('--annotations', type=Path, required=True)
    parser.add_argument('--mirror-manifest', type=Path, required=True)
    parser.add_argument('--source-manifest', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--limit', type=int, default=128)
    args = parser.parse_args()
    if args.limit < 1:
        raise ValueError('Expected a positive download limit')
    base = args.base_data.resolve()
    raw = json.loads(args.annotations.read_bytes())
    mirror = json.loads(args.mirror_manifest.read_bytes())
    sources = json.loads(args.source_manifest.read_bytes())
    if mirror['annotation_sha256'] != sha(args.annotations) or not re.fullmatch('[0-9a-f]{40}', mirror['revision']):
        raise ValueError('Original annotation/mirror revision identity differs')
    if {c['id']: c['name'] for c in raw['categories'] if c['id'] in EXCLUDED} != {
            4: 'Other plastic bottle', 5: 'Clear plastic bottle', 30: 'Magazine paper',
            31: 'Tissues', 32: 'Wrapping paper', 33: 'Normal paper', 58: 'Unlabeled litter', 59: 'Cigarette'}:
        raise ValueError('Original author category IDs differ')
    train = json.loads((base / 'instances_train.json').read_bytes())
    known = {int(Path(row['file_name']).stem.split('_')[1]): row
             for row in train['images'] if row['source'] == 'taco'}
    groups = {row['group'] for row in known.values()}
    original_images = {row['id']: row for row in raw['images']}
    by_image = collections.defaultdict(list)
    # Original TACO contains repeated annotation IDs309/4040. Compare object
    # content as a multiset; a dict keyed by ID silently loses real objects.
    def fingerprint(annotation):
        return annotation['image_id'], annotation['category_id'], tuple(annotation['bbox'])
    original_annotations = collections.Counter(fingerprint(row) for row in raw['annotations'])
    duplicate_ids = {key: value for key, value in collections.Counter(row['id'] for row in raw['annotations']).items() if value > 1}
    for annotation in raw['annotations']:
        by_image[annotation['image_id']].append(annotation)
    compared = 0
    for record in sources['sources']:
        path = Path(record['path'])
        if sha(path) != record['sha256']:
            raise ValueError('Existing supplied TACO source export changed')
        subset = json.loads(path.read_bytes())
        for row in subset['images']:
            if row['id'] not in known:
                continue
            full = original_images[row['id']]
            source_name = row['file_name'][7:] if row['file_name'].startswith('images/') else row['file_name']
            if any(full[key] != row[key] for key in ['width', 'height']) or full['file_name'] != source_name:
                raise ValueError('Full/subset author image metadata conflict')
        original_source = path.parent / 'source/annotations_all_categories_original.json'
        original_subset = json.loads(original_source.read_bytes())
        expected = collections.Counter(fingerprint(annotation) for annotation in original_subset['annotations']
                                       if annotation['image_id'] in known)
        if any(original_annotations[key] < count for key, count in expected.items()):
            raise ValueError('Full/original-subset author object content conflicts')
        for annotation in original_subset['annotations']:
            if annotation['image_id'] not in known:
                continue
            compared += 1
    candidates = []
    for row in raw['images']:
        group = 'taco_' + row['file_name'].split('/')[0]
        if group not in groups or row['id'] in known:
            continue
        annotations = by_image[row['id']]
        if not annotations or any(a['category_id'] in EXCLUDED for a in annotations):
            continue
        if Path(row['file_name']).is_absolute() or '..' in Path(row['file_name']).parts:
            raise ValueError('Invalid author filename')
        candidates.append(dict(row, group=group, author_annotations=annotations))
    selected, per_group = [], collections.Counter()
    for row in sorted(candidates, key=lambda row: hashlib.sha256(('taco-natural-negative-v1:' + str(row['id'])).encode()).hexdigest()):
        if len(selected) >= args.limit:
            break
        if per_group[row['group']] >= 16:
            continue
        selected.append(row)
        per_group[row['group']] += 1
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    (output / 'raw').mkdir()
    (output / 'images').mkdir()
    report = dict(training_eligible=False, reviewed=False, base_data=str(base),
        base_manifest_sha256=sha(base / 'manifest.json'), annotation_source=str(args.annotations.resolve()),
        annotation_sha256=sha(args.annotations), original_author_repository='https://github.com/pedropro/TACO',
        mirror='https://huggingface.co/datasets/pictograph/taco', mirror_revision=mirror['revision'],
        annotation_rule='Use original TACO category IDs, not the alphabetically remapped IDs of the mirror. Exclude every task-cigarette/paper/plastic-bottle or Unlabeled-litter image. Only already-declared train batches; no new holdout parent.',
        source_comparison_objects=compared, full_original_duplicate_annotation_ids=duplicate_ids,
        source_comparison='Original supplied source object multisets match full author metadata; canonical packages add images/ prefix, clamp boundary boxes and assign unique IDs. No source/evaluation annotation is modified.',
        candidates=len(candidates), selected=len(selected),
        source_group_counts=dict(per_group), source_sha256=sha(__file__), downloads=[],
        scope='Download quarantine only. Exact/D4 duplicate screening and explicit visual review required before creating any dataset. Original sources and fixed splits remain read-only.')
    (output / 'selection.json').write_text(json.dumps(dict(report, rows=selected), indent=2))
    (output / 'download_source.py').write_bytes(Path(__file__).read_bytes())

    def fetch(row):
        name = '%04d.jpg' % row['id']
        destination = output / 'raw' / name
        urls = [row['flickr_url'], 'https://huggingface.co/datasets/pictograph/taco/resolve/' +
                mirror['revision'] + '/train/' + row['file_name'].replace('/', '_')]
        result = dict(image_id=row['id'], file_name=row['file_name'], group=row['group'], attempts=[])
        for url in urls:
            try:
                with urllib.request.urlopen(url, timeout=40) as response:
                    payload = response.read(32 * 1024 * 1024 + 1)
                    if len(payload) > 32 * 1024 * 1024:
                        raise ValueError('Unexpectedly large source image')
                destination.write_bytes(payload)
                with Image.open(destination) as image:
                    orientation = image.getexif().get(274, 1)
                    normalized = ImageOps.exif_transpose(image).convert('RGB')
                    if normalized.size != (row['width'], row['height']):
                        raise ValueError('Normalized native dimensions differ from author metadata')
                    canonical = output / 'images' / ('taco_negative_%04d.png' % row['id'])
                    normalized.save(canonical)
                result.update(ok=True, url=url, raw_sha256=sha(destination), raw_bytes=destination.stat().st_size,
                    canonical_path=str(canonical), canonical_sha256=sha(canonical), width=row['width'],
                    height=row['height'], original_orientation=orientation, author_annotations=row['author_annotations'])
                return result
            except Exception as error:
                result['attempts'].append(dict(url=url, error=repr(error)))
        result['ok'] = False
        return result

    with concurrent.futures.ThreadPoolExecutor(max_workers=6) as pool:
        futures = [pool.submit(fetch, row) for row in selected]
        for index, future in enumerate(concurrent.futures.as_completed(futures), 1):
            report['downloads'].append(future.result())
            if index % 8 == 0 or index == len(selected):
                report.update(completed=index, downloaded=sum(row.get('ok', False) for row in report['downloads']))
                temporary = output / 'manifest.tmp'
                temporary.write_text(json.dumps(report, indent=2))
                temporary.replace(output / 'manifest.json')
                print(json.dumps(dict(completed=index, selected=len(selected), downloaded=report['downloaded'])), flush=True)


if __name__ == '__main__':
    main()
