#!/usr/bin/env python3
"""Review train-only author-labeled confusers, then finalize their crop dataset."""
import argparse
import collections
import hashlib
import json
import math
import os
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw


QUOTAS = {'Glass bottle': 12, 'Plastic film': 16, 'Other plastic wrapper': 16,
    'Aluminium foil': 8, 'Single-use carrier bag': 12, 'Styrofoam piece': 12,
    'Disposable plastic cup': 12, 'Paper cup': 12, 'Drink carton': 8,
    'Other carton': 12, 'Disposable food container': 6, 'Plastic utensils': 8,
    'Aerosol': 3, 'Pop tab': 8, 'Clear plastic bottle': 16, 'Other plastic bottle': 8}


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def intersect(a, b):
    return max(0, min(a[2], b[2]) - max(a[0], b[0])) * max(0, min(a[3], b[3]) - max(a[1], b[1]))


def audit_duplicates(out):
    from prepare_focus import hashes
    from audit_swim3_paper import transformed_hashes
    manifest = json.loads((out / 'manifest.json').read_text())
    base = Path(manifest['base_data'])
    if sha(base / 'manifest.json') != manifest['base_manifest_sha256']:
        raise ValueError('Reference data identity changed')
    references = []
    for split in ['train', 'val', 'test', 'external_val', 'external_test']:
        for row in json.loads((base / ('instances_' + split + '.json')).read_text())['images']:
            path = base / row['file_name']
            ph, dh = hashes(path)
            references.append(dict(split=split, file_name=row['file_name'], ph=ph, dh=dh, sha256=sha(path)))
    rp = np.array([r['ph'] for r in references])
    rd = np.array([r['dh'] for r in references])
    checked, accepted = [], []
    for row in manifest['added_records']:
        path = out / row['file_name']
        if sha(path) != row['sha256']:
            raise ValueError('Proposed crop pixels changed')
        transforms = transformed_hashes(path)
        matches = {(r['split'], r['file_name']) for r in references if r['sha256'] == row['sha256']}
        for ph, dh in transforms:
            indices = np.flatnonzero((np.unpackbits(ph ^ rp, axis=1).sum(1) <= 4) & (np.unpackbits(dh ^ rd, axis=1).sum(1) <= 4))
            matches.update((references[i]['split'], references[i]['file_name']) for i in indices)
        previous = [old_name for old_ph, old_dh, old_name in accepted if any(
            np.unpackbits(ph ^ old_ph).sum() <= 4 and np.unpackbits(dh ^ old_dh).sum() <= 4 for ph, dh in transforms)]
        eligible = not matches and not previous
        checked.append(dict(file_name=row['file_name'], sha256=row['sha256'], eligible=eligible,
            existing_matches=sorted(matches), earlier_crop_matches=previous))
        if eligible:
            accepted.append((*transforms[0], row['file_name']))
    report = dict(proposal_manifest_sha256=sha(out / 'manifest.json'), reference_images=len(references),
        records=checked, accepted_images=sum(r['eligible'] for r in checked),
        method='Exact SHA plus all eight transforms: pHash<=4 AND dHash<=4. Against full base data and previous retained crops.',
        scope='Image identity filtering only. Evaluation images are hashed, not previewed or model-scored. Source parent train roles preserved.', script_sha256=sha(__file__))
    (out / 'duplicate_audit.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(dict(accepted_images=report['accepted_images'], rejected_images=len(checked) - report['accepted_images'])))


def finalize(out, review_path):
    path = out / 'manifest.json'
    manifest = json.loads(path.read_text())
    review = json.loads(review_path.read_text())
    if manifest['training_eligible'] or review['proposal_manifest_sha256'] != sha(path):
        raise ValueError('Expected an unmodified, not-yet-trained proposal')
    proposal = out / 'proposal_train.json'
    if sha(proposal) != manifest['proposal_annotations_sha256'] or (out / 'instances_train.json').read_bytes() != proposal.read_bytes():
        raise ValueError('Proposed training annotations changed before review')
    records = {r['file_name']: r for r in manifest['added_records']}
    audit_path = out / 'duplicate_audit.json'
    audit = json.loads(audit_path.read_text())
    if review['duplicate_audit_sha256'] != sha(audit_path) or audit['proposal_manifest_sha256'] != sha(path):
        raise ValueError('Expected the matching duplicate audit')
    eligible = {r['file_name'] for r in audit['records'] if r['eligible']}
    decisions = {r['file_name']: r for r in review['decisions']}
    if len(decisions) != len(review['decisions']) or set(decisions) != set(records):
        raise ValueError('Review must cover every proposed crop once')
    accepted = set()
    for name, decision in decisions.items():
        if decision['sha256'] != records[name]['sha256'] or sha(out / name) != decision['sha256']:
            raise ValueError('Reviewed crop pixels differ')
        if decision['decision'] not in ['accept', 'exclude']:
            raise ValueError('Expected an explicit crop decision')
        if decision['decision'] == 'accept':
            if name not in eligible:
                raise ValueError('A duplicate crop cannot be finalized')
            accepted.add(name)
    doc = json.loads(proposal.read_text())
    doc['images'] = [row for row in doc['images'] if row['file_name'] not in records or row['file_name'] in accepted]
    image_ids = {row['id'] for row in doc['images']}
    doc['annotations'] = [a for a in doc['annotations'] if a['image_id'] in image_ids]
    for name, digest in manifest['preserved_split_sha256'].items():
        if sha(out / name) != digest:
            raise ValueError('A fixed evaluation split changed')
    (out / 'instances_train.json').write_text(json.dumps(doc))
    manifest.update(training_eligible=True, reviewed_records=[records[name] for name in sorted(accepted)],
        accepted_crop_images=len(accepted), total_train_images=len(doc['images']), total_train_objects=len(doc['annotations']),
        review_path=str(review_path.resolve()), review_sha256=sha(review_path),
        proposal_manifest_sha256=review['proposal_manifest_sha256'], finalize_script_sha256=sha(__file__),
        classes=[r['name'] for r in doc['categories']])
    path.write_text(json.dumps(manifest, indent=2))
    print(json.dumps({key: manifest[key] for key in ['accepted_crop_images', 'total_train_images', 'total_train_objects']}))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--base-data', type=Path)
    parser.add_argument('--source', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--review', type=Path)
    parser.add_argument('--audit-duplicates', action='store_true')
    args = parser.parse_args()
    out = args.output.resolve()
    if args.audit_duplicates:
        audit_duplicates(out)
        return
    if args.review:
        finalize(out, args.review)
        return
    if not args.base_data or not args.source:
        raise ValueError('Preparing crops needs --base-data and --source')
    base = args.base_data.resolve()
    doc = json.loads((base / 'instances_train.json').read_text())
    parents = {int(Path(row['file_name']).stem.split('_')[1]): row for row in doc['images'] if row['source'] == 'taco'}
    original, names, images, sources = {}, {}, {}, []
    for path in sorted(args.source.glob('TACO_*/annotations_all_categories.json')):
        raw = json.loads(path.read_text())
        sources.append(dict(path=str(path.resolve()), sha256=sha(path)))
        names.update({row['id']: row['name'] for row in raw['categories']})
        for row in raw['images']:
            if row['id'] in parents:
                images[row['id']] = row
        for annotation in raw['annotations']:
            if annotation['image_id'] not in parents:
                continue  # No validation/test annotation is used as a training source.
            previous = original.get(annotation['id'])
            if previous and any(previous[key] != annotation[key] for key in ['image_id', 'category_id', 'bbox']):
                raise ValueError('Conflicting author annotation exports')
            original[annotation['id']] = annotation
    if not sources:
        raise ValueError('No original author annotation exports')
    by_image, known, candidates = collections.defaultdict(list), collections.defaultdict(list), collections.defaultdict(list)
    for a in doc['annotations']:
        known[a['image_id']].append(a)
    for a in original.values():
        by_image[a['image_id']].append(a)
        if names[a['category_id']] in QUOTAS:
            candidates[names[a['category_id']]].append(a)
    out.mkdir(parents=True, exist_ok=False)
    (out / 'images').mkdir()
    (out / 'resized896').mkdir()
    files = {r['file_name'] for r in doc['images']}
    preserved = {}
    for split in ['val', 'test', 'external_val', 'external_test']:
        name = 'instances_' + split + '.json'
        raw = (base / name).read_bytes()
        (out / name).write_bytes(raw)
        preserved[name] = sha(out / name)
        files.update(r['file_name'] for r in json.loads(raw)['images'])
    for name in sorted(files):
        os.link(base / name, out / name)
    for path in (base / 'resized896').glob('*.png'):
        os.link(path, out / 'resized896' / path.name)
    next_image = max(row['id'] for row in doc['images']) + 1
    next_annotation = max(a['id'] for a in doc['annotations']) + 1
    selected, per_image, rejected = [], collections.Counter(), collections.Counter()
    for label in sorted(QUOTAS, key=lambda key: (len(candidates[key]), key)):
        count = 0
        for annotation in sorted(candidates[label], key=lambda a: hashlib.sha256(('taco-hard-crop-v1:' + str(a['id'])).encode()).hexdigest()):
            if count >= QUOTAS[label]:
                break
            parent = parents[annotation['image_id']]
            if per_image[parent['id']] >= 2:
                rejected['parent_crop_cap'] += 1
                continue
            width, height = parent['width'], parent['height']
            if (images[annotation['image_id']]['width'], images[annotation['image_id']]['height']) != (width, height):
                raise ValueError('Source/normalized training geometry differs')
            x, y, w, h = map(float, annotation['bbox'])
            if not (np.isfinite([x, y, w, h]).all() and min(w, h) >= 8 and max(w, h) <= min(width, height)):
                rejected['small_or_nonfitting_author_box'] += 1
                continue
            side = min(min(width, height), max(96, math.ceil(max(w, h) * 1.8)))
            left = max(0, min(width - side, math.floor(x + w / 2 - side / 2)))
            top = max(0, min(height - side, math.floor(y + h / 2 - side / 2)))
            region = [left, top, left + side, top + side]
            # Unlabeled litter may itself contain a task-class object.
            ambiguous = []
            for other in by_image[annotation['image_id']]:
                ox, oy, ow, oh = other['bbox']
                if names[other['category_id']] == 'Unlabeled litter' and intersect(region, [ox, oy, ox + ow, oy + oh]) > 0:
                    ambiguous.append(other['id'])
            if ambiguous:
                rejected['unlabeled_litter_intersects_crop'] += 1
                continue
            source = base / parent['file_name']
            with Image.open(source) as image:
                if image.size != (width, height) or image.getexif().get(274, 1) != 1:
                    raise ValueError('Expected normalized training pixels')
                cropped = image.convert('RGB').crop(tuple(region))
            name = 'images/taco_hard_%s_%s.jpg' % (annotation['image_id'], annotation['id'])
            cropped.save(out / name, quality=95)
            propagated = []
            for a in known[parent['id']]:
                ax, ay, aw, ah = a['bbox']
                bounds = [max(0, ax - left), max(0, ay - top), min(side, ax + aw - left), min(side, ay + ah - top)]
                bw, bh = bounds[2] - bounds[0], bounds[3] - bounds[1]
                if min(bw, bh) < 2:
                    continue
                item = dict(id=next_annotation, image_id=next_image, category_id=a['category_id'],
                    bbox=[bounds[0], bounds[1], bw, bh], area=bw * bh, iscrowd=0, source_training_annotation_id=a['id'])
                doc['annotations'].append(item)
                propagated.append(item)
                next_annotation += 1
            doc['images'].append(dict(id=next_image, file_name=name, width=side, height=side,
                supervised_classes=parent['supervised_classes'], source='taco_hard_crop', group=parent['group']))
            selected.append(dict(file_name=name, sha256=sha(out / name), image_id=next_image,
                parent_file_name=parent['file_name'], parent_sha256=sha(source), parent_image_id=parent['id'],
                original_image_id=annotation['image_id'], original_annotation_id=annotation['id'],
                source_category=label, source_box=annotation['bbox'], crop_region=region,
                known_task_annotations=propagated, chosen_object_in_crop=[x - left, y - top, x + w - left, y + h - top]))
            next_image += 1
            per_image[parent['id']] += 1
            count += 1
    proposed = json.dumps(doc)
    (out / 'instances_train.json').write_text(proposed)
    (out / 'proposal_train.json').write_text(proposed)
    report = dict(training_eligible=False, base_data=str(base), base_manifest_sha256=sha(base / 'manifest.json'),
        sources=sources, added_records=selected, added_crop_images=len(selected),
        category_counts=dict(collections.Counter(r['source_category'] for r in selected)),
        negative_crop_images=sum(not r['known_task_annotations'] for r in selected),
        rejection_counts=dict(rejected), preserved_split_sha256=preserved,
        proposal_annotations_sha256=sha(out / 'proposal_train.json'), script_sha256=sha(__file__),
        scope='Train-only deterministic author-box crops. Task positives in each crop are clipped and retained, not relabeled as background. Unlabeled-litter crops excluded. Original four evaluation JSON files unchanged. Needs training-only visual review before finalization.')
    (out / 'manifest.json').write_text(json.dumps(report, indent=2))
    for first in range(0, len(selected), 16):
        canvas = Image.new('RGB', (1200, 1200), 'white')
        text = ImageDraw.Draw(canvas)
        for j, row in enumerate(selected[first:first + 16]):
            image = Image.open(out / row['file_name']).convert('RGB')
            draw = ImageDraw.Draw(image)
            draw.rectangle(row['chosen_object_in_crop'], outline='red', width=2)
            for a in row['known_task_annotations']:
                x, y, w, h = a['bbox']
                draw.rectangle([x, y, x + w, y + h], outline='cyan', width=2)
            image.thumbnail((292, 267))
            x, y = j % 4 * 300, j // 4 * 300
            canvas.paste(image, (x, y + 30))
            text.text((x + 2, y + 2), str(first + j) + ' ' + row['source_category'], fill='black')
        canvas.save(out / ('training_review_%02d.jpg' % (first // 16)))
    print(json.dumps({key: report[key] for key in ['added_crop_images', 'category_counts', 'negative_crop_images', 'rejection_counts']}, indent=2))


if __name__ == '__main__':
    main()
