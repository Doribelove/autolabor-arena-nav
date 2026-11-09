#!/usr/bin/env python3
"""Screen source-train ground-photo captures before visual/box review."""
import argparse
import collections
import hashlib
import json
from pathlib import Path
import re
import zipfile

import numpy as np
from PIL import Image, ImageDraw

from audit_swim3_paper import transformed_hashes
from prepare_focus import hashes


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def capture(name):
    match = re.match(r'IMG_(\d+)', Path(name).name)
    return 'IMG_' + match.group(1) if match else None


def boxes_from_yolo(path, width, height):
    boxes = []
    for line in path.read_text().splitlines():
        if not line.strip():
            continue
        values = np.asarray([float(value) for value in line.split()])
        if values[0] != 0 or not np.isfinite(values).all():
            raise ValueError('Invalid cigarette class or nonfinite annotation')
        if len(values) == 5:
            cx, cy, w, h = values[1:]
            box = np.array([cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2])
        elif len(values) >= 7 and len(values) % 2 == 1:
            polygon = values[1:].reshape(-1, 2)
            box = np.r_[polygon.min(0), polygon.max(0)]
        else:
            raise ValueError('Expected YOLO box or polygon coordinates')
        if box.min() < -1e-5 or box.max() > 1 + 1e-5 or min(box[2:] - box[:2]) <= 0:
            raise ValueError('Invalid/outside source box')
        boxes.append((np.clip(box, 0, 1) * [width, height, width, height]).tolist())
    if not boxes:
        raise ValueError('No positive cigarette boxes')
    return boxes


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--reserved-salsa-plan', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    source = args.source.resolve()
    downloaded = json.loads((source / 'eyad_download.json').read_bytes())
    if downloaded['training_eligible'] or downloaded['status'] != 'downloaded_train_quarantine':
        raise ValueError('Expected downloaded train-only source quarantine')
    archive = source / 'eyad_v1.zip'
    if sha(archive) != downloaded['archive_sha256']:
        raise ValueError('Original source archive changed')
    original_hashes = {row['member']: row['sha256'] for row in downloaded['extracted_train_and_source_docs']}
    roles = collections.defaultdict(set)
    with zipfile.ZipFile(archive) as z:
        for name in z.namelist():
            if re.search(r'/(train|valid|test)/images/', name) and capture(name):
                roles[capture(name)].add(name.split('/')[1])
    # Filename role screening uses central-directory names only. Source held-out
    # pixels and annotations are neither extracted nor used for training.
    train_root = source / 'eyad_train_only/Cigarettesbutts/train'
    grouped = collections.defaultdict(list)
    for path in sorted((train_root / 'images').glob('IMG_*')):
        grouped[capture(path.name)].append(path)
    selected = []
    for key, paths in sorted(grouped.items()):
        candidates = []
        for path in paths:
            member = str(path.relative_to(source / 'eyad_train_only'))
            if sha(path) != original_hashes[member]:
                raise ValueError('Source training image changed')
            with Image.open(path) as im:
                small = np.asarray(im.convert('RGB').resize((64, 64)), dtype=np.float32)
            color = float(np.abs(small[..., 0] - small[..., 1]).mean()
                + np.abs(small[..., 1] - small[..., 2]).mean())
            candidates.append((color, path.name, path))
        # Select one color variant per capture before inspecting annotations or
        # predictions. Grey/rotated copies do not increase the sample count.
        color, _, path = max(candidates, key=lambda value: (value[0], value[1]))
        selected.append(dict(capture=key, path=path, colorfulness=color, variants=len(paths),
            source_roles=sorted(roles[key])))
    references = []
    protected = {}
    for split in ['train', 'val', 'test', 'external_val', 'external_test']:
        path = args.data / ('instances_' + split + '.json')
        if split != 'train':
            protected[path.name] = sha(path)
        for row in json.loads(path.read_bytes())['images']:
            image_path = args.data / row['file_name']
            ph, dh = hashes(image_path)
            references.append(dict(file_name=row['file_name'], split=split, sha256=sha(image_path), ph=ph, dh=dh))
    plan = json.loads(args.reserved_salsa_plan.read_bytes())
    for row in plan['rows']:
        if row['proposed_split'] not in ['val', 'test']:
            continue
        path = Path(plan['source_manifest']).parent / 'images' / row['file_name']
        if sha(path) != row['sha256']:
            raise ValueError('Reserved source image changed')
        ph, dh = hashes(path)
        references.append(dict(file_name=str(path), split='salsa_' + row['proposed_split'],
            sha256=row['sha256'], ph=ph, dh=dh))
    rp = np.array([row['ph'] for row in references])
    rd = np.array([row['dh'] for row in references])
    held = np.array([row['split'] != 'train' for row in references])
    retained, records, previous = [], [], []
    for index, row in enumerate(selected):
        path = row.pop('path')
        reasons, boxes, near = [], [], set()
        if row['source_roles'] != ['train']:
            reasons.append('capture_also_in_source_valid_or_test')
        with Image.open(path) as im:
            width, height = im.size
            if im.getexif().get(274, 1) != 1:
                reasons.append('unhandled_exif_orientation')
            im.verify()
        label = train_root / 'labels' / (path.stem + '.txt')
        if sha(label) != original_hashes[str(label.relative_to(source / 'eyad_train_only'))]:
            raise ValueError('Source annotation changed')
        try:
            boxes = boxes_from_yolo(label, width, height)
        except ValueError as error:
            reasons.append(str(error))
        transforms = transformed_hashes(path)
        for ph, dh in transforms:
            dp = np.unpackbits(ph ^ rp, axis=1).sum(1)
            dd = np.unpackbits(dh ^ rd, axis=1).sum(1)
            ids = np.flatnonzero(((dp <= 8) & (dd <= 8)) | (held & ((dp <= 12) | (dd <= 12))))
            near.update((references[i]['split'], references[i]['file_name']) for i in ids)
        if near:
            reasons.append('existing_or_reserved_identity_similarity')
        duplicate = [key for old_ph, old_dh, key in previous if any(
            np.unpackbits(ph ^ old_ph).sum() <= 8 and np.unpackbits(dh ^ old_dh).sum() <= 8
            for ph, dh in transforms)]
        if duplicate:
            reasons.append('new_capture_near_duplicate')
        record = dict(row, source_path=str(path), label_path=str(label), sha256=sha(path),
            label_sha256=sha(label), width=width, height=height, boxes_xyxy=boxes,
            eligible_for_review=not reasons, reasons=reasons, existing_matches=sorted(near), new_matches=duplicate)
        if not reasons:
            record['review_id'] = len(retained)
            retained.append(record)
            previous.append((*transforms[0], row['capture']))
        records.append(record)
        if index % 40 == 0:
            print(json.dumps(dict(captures_reviewed=index + 1, total=len(selected))), flush=True)
    args.output.mkdir(parents=True, exist_ok=False)
    pages = []
    for first in range(0, len(retained), 16):
        canvas = Image.new('RGB', (1600, 1320), 'white')
        text = ImageDraw.Draw(canvas)
        for i, row in enumerate(retained[first:first + 16]):
            with Image.open(row['source_path']) as im:
                tile = im.convert('RGB')
            draw = ImageDraw.Draw(tile)
            for box in row['boxes_xyxy']:
                draw.rectangle(box, outline='red', width=2)
            tile.thumbnail((390, 290))
            x, y = i % 4 * 400, i // 4 * 330
            canvas.paste(tile, (x + 4, y + 30))
            text.text((x + 4, y + 5), '%03d %s %dboxes' % (row['review_id'], row['capture'], len(row['boxes_xyxy'])), fill='black')
        path = args.output / ('ground_train_%02d.jpg' % (first // 16))
        canvas.save(path, quality=95)
        pages.append(dict(file=path.name, sha256=sha(path)))
    report = dict(training_eligible=False, review_complete=False, source_archive_sha256=sha(archive),
        source_download_sha256=sha(source / 'eyad_download.json'), data=str(args.data.resolve()),
        data_manifest_sha256=sha(args.data / 'manifest.json'), protected_split_sha256=protected,
        reserved_plan_sha256=sha(args.reserved_salsa_plan), source_train_captures=len(selected),
        source_train_variants=sum(row['variants'] for row in selected), reference_images=len(references),
        retained_for_review=len(retained), records=records, pages=pages,
        rejection_counts=dict(collections.Counter(reason for row in records for reason in row['reasons'])),
        identity_method='One color variant/capture; exclude sourceheldout capture IDs. D4pHash<=8 ANDdHash<=8 existing; conservative pHash<=12 ORdHash<=12 against heldout/reserved, no heldout preview. Hash screening does not prove physical-scene independence.',
        source_sha256=sha(__file__), annotation_scope='Original author mixedYOLO box/polygon labels converted to enclosing boxes. Need actual ground-target/box visual review before use. No final-test predictions, new GT labels or vehicle operations.')
    (args.output / 'audit.json').write_text(json.dumps(report, indent=2))
    (args.output / 'audit_source.py').write_bytes(Path(__file__).read_bytes())
    print(json.dumps({key: report[key] for key in ['source_train_captures', 'reference_images', 'retained_for_review', 'rejection_counts']}), flush=True)


if __name__ == '__main__':
    main()
