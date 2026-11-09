#!/usr/bin/env python3
"""Identity-screen quarantined train-batch non-target photos for review."""
import argparse
import collections
import hashlib
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from audit_swim3_paper import transformed_hashes
from prepare_focus import hashes


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--review', type=Path, required=True)
    parser.add_argument('--reserved-salsa-plan', type=Path, required=True)
    args = parser.parse_args()
    root = args.review.resolve()
    output = root / 'audit.json'
    if output.exists():
        raise FileExistsError(output)
    manifest_path = root / 'manifest.json'
    manifest = json.loads(manifest_path.read_bytes())
    if manifest['training_eligible'] or manifest['completed'] != manifest['selected']:
        raise ValueError('Expected finished, untrained quarantine')
    base = Path(manifest['base_data'])
    if sha(base / 'manifest.json') != manifest['base_manifest_sha256']:
        raise ValueError('Audited canonical data identity changed')
    if sha(manifest['annotation_source']) != manifest['annotation_sha256']:
        raise ValueError('Original author metadata changed')
    train = json.loads((base / 'instances_train.json').read_bytes())
    train_groups = {row['group'] for row in train['images'] if row['source'] == 'taco'}
    references = []
    for split in ['train', 'val', 'test', 'external_val', 'external_test']:
        doc = json.loads((base / ('instances_' + split + '.json')).read_bytes())
        if split != 'train' and any(row['source'] == 'taco' and row['group'] in train_groups for row in doc['images']):
            raise ValueError('Existing train/held-out source batches overlap')
        for row in doc['images']:
            path = base / row['file_name']
            ph, dh = hashes(path)
            references.append(dict(split=split, path=str(path), sha256=sha(path), ph=ph, dh=dh))
    plan = json.loads(args.reserved_salsa_plan.read_bytes())
    source = Path(plan['source_manifest']).parent / 'images'
    for row in plan['rows']:
        if row['proposed_split'] not in ['val', 'test']:
            continue
        path = source / row['file_name']
        if sha(path) != row['sha256']:
            raise ValueError('Reserved source identity changed')
        ph, dh = hashes(path)
        references.append(dict(split='salsa_' + row['proposed_split'], path=str(path), sha256=row['sha256'], ph=ph, dh=dh))
    rp, rd = np.array([row['ph'] for row in references]), np.array([row['dh'] for row in references])
    records, retained, previous = [], [], []
    for row in sorted(manifest['downloads'], key=lambda row: row['image_id']):
        if not row.get('ok'):
            records.append(dict(image_id=row['image_id'], eligible_for_review=False, reasons=['download_failed']))
            continue
        path = Path(row['canonical_path'])
        if sha(path) != row['canonical_sha256'] or row['group'] not in train_groups:
            raise ValueError('Downloaded training source identity/role differs')
        if any(a['category_id'] in [4, 5, 30, 31, 32, 33, 58, 59] for a in row['author_annotations']):
            raise ValueError('Task-positive/ambiguous source cannot be a negative')
        with Image.open(path) as image:
            if image.size != (row['width'], row['height']) or image.getexif().get(274, 1) != 1:
                raise ValueError('Expected normalized native pixels')
        # PNG getexif() may load image data; verify() needs a fresh decoder.
        with Image.open(path) as image:
            image.verify()
        transforms = transformed_hashes(path)
        matches = {(reference['split'], reference['path']) for reference in references
                   if reference['sha256'] == row['canonical_sha256']}
        for ph, dh in transforms:
            ids = np.flatnonzero((np.unpackbits(ph ^ rp, axis=1).sum(1) <= 4) &
                                 (np.unpackbits(dh ^ rd, axis=1).sum(1) <= 4))
            matches.update((references[i]['split'], references[i]['path']) for i in ids)
        new_matches = [name for old_ph, old_dh, name in previous if any(
            np.unpackbits(ph ^ old_ph).sum() <= 4 and np.unpackbits(dh ^ old_dh).sum() <= 4 for ph, dh in transforms)]
        reasons = (['existing_exact_or_D4_duplicate'] if matches else []) + (['new_D4_duplicate'] if new_matches else [])
        record = dict(row, eligible_for_review=not reasons, reasons=reasons,
                      existing_matches=sorted(matches), new_matches=new_matches)
        if not reasons:
            record['review_id'] = len(retained)
            retained.append(record)
            previous.append((*transforms[0], row['image_id']))
        records.append(record)
    categories = {row['id']: row['name'] for row in json.loads(Path(manifest['annotation_source']).read_bytes())['categories']}
    pages = []
    for first in range(0, len(retained), 16):
        canvas = Image.new('RGB', (1600, 1200), 'white')
        draw = ImageDraw.Draw(canvas)
        for j, row in enumerate(retained[first:first + 16]):
            with Image.open(row['canonical_path']) as source_image:
                image = source_image.convert('RGB')
            factor = min(392 / image.width, 250 / image.height)
            image = image.resize((max(1, round(image.width * factor)), max(1, round(image.height * factor))))
            boxes = ImageDraw.Draw(image)
            for annotation in row['author_annotations']:
                x, y, w, h = annotation['bbox']
                box = [max(0, x) * factor, max(0, y) * factor,
                    min(row['width'], x + w) * factor, min(row['height'], y + h) * factor]
                boxes.rectangle(box, outline='red', width=1)
            x, y = j % 4 * 400, j // 4 * 300
            canvas.paste(image, (x + 4, y + 45))
            draw.text((x + 4, y + 3), '%d id%d %s' % (row['review_id'], row['image_id'], row['group']), fill='black')
            labels = ','.join(sorted({categories[a['category_id']] for a in row['author_annotations']}))
            draw.text((x + 4, y + 20), labels[:63], fill='black')
        name = 'natural_negatives_%02d.jpg' % (first // 16)
        canvas.save(root / name)
        pages.append(dict(file=name, sha256=sha(root / name)))
    report = dict(training_eligible=False, review_complete=False, manifest_sha256=sha(manifest_path),
        base_manifest_sha256=manifest['base_manifest_sha256'], reserved_plan_sha256=sha(args.reserved_salsa_plan),
        reference_images=len(references), retained_for_review=len(retained), records=records, pages=pages,
        rejection_counts=dict(collections.Counter(reason for row in records for reason in row['reasons'])),
        identity_method='Exact bytes plus all8D4 transforms, pHash<=4 ANDdHash<=4; all canonical data and reservedSALSA heldouts. No test preview/model scoring.',
        scope='Only image-identity/author-role screening and train-photo review sheets. No source label change or training admission; requires explicit review decisions.',
        script_sha256=sha(__file__))
    output.write_text(json.dumps(report, indent=2))
    (root / 'audit_source.py').write_bytes(Path(__file__).read_bytes())
    print(json.dumps({key: report[key] for key in ['reference_images', 'retained_for_review', 'rejection_counts']}))


if __name__ == '__main__':
    main()
