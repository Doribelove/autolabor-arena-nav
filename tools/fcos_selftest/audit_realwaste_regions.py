#!/usr/bin/env python3
"""Identity-screen only frozen-train material regions, then make review pages."""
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
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--reserved-plan', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    manifest_path = args.source / 'review_download.json'
    manifest = json.loads(manifest_path.read_bytes())
    if manifest['training_eligible'] or manifest['downloaded'] != manifest['selected']:
        raise ValueError('Expected finished quarantine')
    if sha(args.source / 'region_split_plan.json') != manifest['source_plan_sha256']:
        raise ValueError('Frozen source roles changed')
    references = []
    for split in ['train', 'val', 'test', 'external_val', 'external_test']:
        doc = json.loads((args.data / ('instances_' + split + '.json')).read_bytes())
        for row in doc['images']:
            path = args.data / row['file_name']
            ph, dh = hashes(path)
            references.append(dict(path=str(path.resolve()), split=split, sha256=sha(path), ph=ph, dh=dh))
    reserved = json.loads(args.reserved_plan.read_bytes())
    source_images = Path(reserved['source_manifest']).parent / 'images'
    for row in reserved['rows']:
        if row['proposed_split'] not in ['val', 'test']:
            continue
        path = source_images / row['file_name']
        if sha(path) != row['sha256']:
            raise ValueError('Reserved image identity changed')
        ph, dh = hashes(path)
        references.append(dict(path=str(path.resolve()), split='salsa_' + row['proposed_split'],
            sha256=row['sha256'], ph=ph, dh=dh))
    rp, rd = np.array([row['ph'] for row in references]), np.array([row['dh'] for row in references])
    records, retained, previous = [], [], []
    for row in manifest['files']:
        path = args.source / row['file_name']
        if row['proposed_split'] != 'train' or not row['ok'] or sha(path) != row['sha256']:
            raise ValueError('Review input source or role changed')
        transforms = transformed_hashes(path)
        matches = {(reference['split'], reference['path']) for reference in references if reference['sha256'] == row['sha256']}
        for ph, dh in transforms:
            ids = np.flatnonzero((np.unpackbits(ph ^ rp, axis=1).sum(1) <= 4) &
                (np.unpackbits(dh ^ rd, axis=1).sum(1) <= 4))
            matches.update((references[index]['split'], references[index]['path']) for index in ids)
        new_matches = [name for old_ph, old_dh, name in previous if any(
            np.unpackbits(ph ^ old_ph).sum() <= 4 and np.unpackbits(dh ^ old_dh).sum() <= 4 for ph, dh in transforms)]
        reasons = (['existing_identity_duplicate'] if matches else []) + (['new_identity_duplicate'] if new_matches else [])
        record = dict(row, source_path=str(path.resolve()), eligible_for_review=not reasons,
            reasons=reasons, existing_matches=sorted(matches), new_matches=new_matches,
            supervision_scope='Image-level dominant material only. Whole-image crop region is not a ground-truth object bounding box.')
        if not reasons:
            record['review_id'] = len(retained)
            retained.append(record)
            previous.append((*transforms[0], row['path']))
        records.append(record)
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    pages = []
    for first in range(0, len(retained), 16):
        canvas = Image.new('RGB', (1600, 1200), 'white')
        draw = ImageDraw.Draw(canvas)
        for index, row in enumerate(retained[first:first + 16]):
            with Image.open(row['source_path']) as original:
                image = original.convert('RGB')
            image.thumbnail((390, 260))
            x, y = index % 4 * 400, index // 4 * 300
            canvas.paste(image, (x + 4, y + 36))
            draw.text((x + 4, y + 3), '%d %s' % (row['review_id'], row['category']), fill='black')
            draw.text((x + 4, y + 18), Path(row['path']).name, fill='black')
        name = 'material_regions_%02d.jpg' % (first // 16)
        canvas.save(output / name)
        pages.append(dict(file=name, sha256=sha(output / name)))
    report = dict(training_eligible=False, review_complete=False, source_manifest_sha256=sha(manifest_path),
        source_commit=manifest['commit'], base_data=str(args.data.resolve()),
        base_manifest_sha256=sha(args.data / 'manifest.json'), reserved_plan_sha256=sha(args.reserved_plan),
        reference_images=len(references), retained_for_review=len(retained), records=records, pages=pages,
        rejection_counts=dict(collections.Counter(reason for row in records for reason in row['reasons'])),
        identity_method='Exact SHA plus D4pHash<=4 ANDdHash<=4, canonical train/heldouts and reservedSALSA identities. Heldouts not previewed/scored.',
        annotation_scope='Material-classification regions for possible ROI training only; no FCOS detection labels, object GT boxes or metric positions generated.',
        source_sha256=sha(__file__))
    (output / 'audit.json').write_text(json.dumps(report, indent=2))
    (output / 'audit_source.py').write_bytes(Path(__file__).read_bytes())
    print(json.dumps({key: report[key] for key in ['reference_images', 'retained_for_review', 'rejection_counts']}), flush=True)


if __name__ == '__main__':
    main()
