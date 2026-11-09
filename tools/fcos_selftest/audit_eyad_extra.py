#!/usr/bin/env python3
"""Audit unused author-train cigarette captures; heldouts supply identity descriptors only."""
import argparse
import collections
import hashlib
import json
from pathlib import Path
import re
import time
import zipfile

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageOps

from audit_eyad_ground import boxes_from_yolo


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def capture(name):
    value = Path(name).name.split('.rf.')[0]
    value = re.sub(r'(?:_(?:jpg|jpeg|png|bmp))+$', '', value, flags=re.I)
    return value if re.fullmatch(r'(?:cigbutt\d+|ch_\d+|C\d+)', value, flags=re.I) else None


def fingerprints(path):
    with Image.open(path) as image:
        rgb = np.asarray(image.convert('RGB'))
    views = [Image.fromarray(rgb).convert('L')]
    # Keep the original view as well as its black-border-free view. The native
    # crop is used only for identity descriptors, never a modified training GT.
    y, x = np.nonzero(rgb.max(2) > 16)
    if len(x):
        left, top, right, bottom = int(x.min()), int(y.min()), int(x.max()) + 1, int(y.max()) + 1
        if min(right - left, bottom - top) >= 32 and (left > 2 or top > 2 or right < rgb.shape[1] - 2 or bottom < rgb.shape[0] - 2):
            views.append(Image.fromarray(rgb[top:bottom, left:right]).convert('L'))
    result = []
    for view in views:
        for mirror in [False, True]:
            source = ImageOps.mirror(view) if mirror else view
            for degrees in [0, 90, 180, 270]:
                frame = source.rotate(degrees, expand=True)
                array = np.asarray(frame.resize((32, 32)), np.float32)
                dct = cv2.dct(array)[:8, :8].flatten()
                ph = np.packbits(dct > np.median(dct[1:]))
                array = np.asarray(frame.resize((9, 8)))
                dh = np.packbits((array[:, 1:] > array[:, :-1]).flatten())
                result.append((ph, dh))
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--reference-paths', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    cv2.setNumThreads(1)
    args.output.mkdir(parents=True, exist_ok=False)
    started = time.monotonic()
    source = args.source.resolve()
    metadata = json.loads((source / 'eyad_download.json').read_bytes())
    archive = source / 'eyad_v1.zip'
    if sha(archive) != metadata['archive_sha256']:
        raise ValueError('Original author archive changed')
    original = {r['member']: r['sha256'] for r in metadata['extracted_train_and_source_docs']}
    roles = collections.defaultdict(set)
    with zipfile.ZipFile(archive) as z:
        for name in z.namelist():
            key = capture(name)
            match = re.search(r'/(train|valid|test)/images/', name)
            if key and match:
                roles[key.lower()].add(match.group(1))
    references = json.loads(args.reference_paths.read_bytes())
    base_paths = {r['path'] for r in references}
    protected = {}
    for split in ['train', 'val', 'test', 'external_val', 'external_test']:
        path = args.data / ('instances_' + split + '.json')
        if split != 'train':
            protected[path.name] = sha(path)
        # Only image identity metadata is consumed, no heldout GT, previews or
        # recognition outputs. Heldout images never leave descriptor extraction.
        for row in json.loads(path.read_bytes())['images']:
            image = str((args.data / row['file_name']).resolve())
            if image not in base_paths:
                references.append(dict(path=image, file_name=row['file_name'], split=split))
                base_paths.add(image)
    # Hardlinked sources have identical SHA. Preserve whether any identity is
    # heldout while avoiding repeated native image decoding.
    unique = {}
    for row in references:
        digest = sha(row['path'])
        if digest not in unique:
            unique[digest] = dict(row, sha256=digest, heldout=row['split'] != 'train')
        else:
            unique[digest]['heldout'] |= row['split'] != 'train'
    refs = list(unique.values())
    phs, dhs, owners = [], [], []
    for i, row in enumerate(refs):
        for ph, dh in fingerprints(row['path']):
            phs.append(ph); dhs.append(dh); owners.append(i)
        if i % 400 == 0:
            print(json.dumps(dict(stage='identity_descriptors_only', references=i, elapsed_s=time.monotonic() - started)), flush=True)
    rp, rd, owners = np.asarray(phs), np.asarray(dhs), np.asarray(owners)
    held = np.array([refs[i]['heldout'] for i in owners])
    np.savez_compressed(args.output / 'reference_descriptors.npz', ph=rp, dh=rd, owners=owners)
    (args.output / 'reference_identities.json').write_text(json.dumps(refs, indent=2))
    train = source / 'eyad_train_only/Cigarettesbutts/train'
    groups = collections.defaultdict(list)
    for path in (train / 'images').iterdir():
        key = capture(path.name)
        if key:
            groups[key].append(path)
    records, retained, previous = [], [], []
    for key, paths in sorted(groups.items()):
        colors = []
        for path in paths:
            member = str(path.relative_to(source / 'eyad_train_only'))
            if sha(path) != original[member]:
                raise ValueError('Source author train image changed')
            with Image.open(path) as im:
                rgb = np.asarray(im.convert('RGB').resize((64, 64)), np.float32)
            color = float(abs(rgb[..., 0] - rgb[..., 1]).mean() + abs(rgb[..., 1] - rgb[..., 2]).mean())
            colors.append((color, path.name, path))
        color, _, path = max(colors)
        reasons, matches = [], set()
        if roles[key.lower()] != {'train'}:
            reasons.append('capture_also_in_author_valid_or_test')
        label = train / 'labels' / (path.stem + '.txt')
        if sha(label) != original[str(label.relative_to(source / 'eyad_train_only'))]:
            raise ValueError('Original train annotation changed')
        with Image.open(path) as im:
            width, height = im.size
            if im.getexif().get(274, 1) != 1:
                reasons.append('unsupported_exif')
        try:
            boxes = boxes_from_yolo(label, width, height)
        except ValueError as error:
            boxes = []; reasons.append(str(error))
        transforms = fingerprints(path)
        for ph, dh in transforms:
            dp = np.unpackbits(rp ^ ph, axis=1).sum(1)
            dd = np.unpackbits(rd ^ dh, axis=1).sum(1)
            ids = np.flatnonzero(((dp <= 8) & (dd <= 8)) | (held & ((dp <= 12) | (dd <= 12))))
            matches.update(int(owners[j]) for j in ids)
        if sha(path) in unique or matches:
            reasons.append('existing_or_reserved_identity_similarity')
        duplicate = [name for old_ph, old_dh, name in previous if any(
            np.unpackbits(ph ^ old_ph).sum() <= 8 and np.unpackbits(dh ^ old_dh).sum() <= 8 for ph, dh in transforms)]
        if duplicate:
            reasons.append('new_capture_near_duplicate')
        row = dict(capture=key, source_path=str(path.resolve()), label_path=str(label.resolve()),
            sha256=sha(path), label_sha256=sha(label), source_roles=sorted(roles[key.lower()]),
            width=width, height=height, boxes_xyxy=boxes, variants=len(paths), colorfulness=color,
            eligible_for_review=not reasons, reasons=reasons,
            existing_matches=[dict(file_name=refs[i]['file_name'], split=refs[i]['split']) for i in sorted(matches)],
            new_matches=duplicate)
        if not reasons:
            row['review_id'] = len(retained)
            retained.append(row)
            previous.extend((ph, dh, key) for ph, dh in transforms)
        records.append(row)
    pages = []
    for first in range(0, len(retained), 16):
        canvas = Image.new('RGB', (1600, 1320), 'white')
        draw = ImageDraw.Draw(canvas)
        for i, row in enumerate(retained[first:first + 16]):
            with Image.open(row['source_path']) as im:
                tile = im.convert('RGB')
            for box in row['boxes_xyxy']:
                ImageDraw.Draw(tile).rectangle(box, outline='red', width=2)
            tile.thumbnail((390, 290))
            x, y = i % 4 * 400, i // 4 * 330
            canvas.paste(tile, (x + 4, y + 30))
            draw.text((x + 4, y + 5), '%03d %s %dboxes' % (row['review_id'], row['capture'], len(row['boxes_xyxy'])), fill='black')
        path = args.output / ('extra_train_%02d.jpg' % (first // 16))
        canvas.save(path, quality=95)
        pages.append(dict(file=path.name, sha256=sha(path)))
    result = dict(training_eligible=False, review_complete=False, source_archive_sha256=sha(archive),
        data=str(args.data.resolve()), data_manifest_sha256=sha(args.data / 'manifest.json'),
        protected_split_sha256=protected, source_train_captures=len(groups), retained_for_review=len(retained),
        reference_images=len(refs), records=records, pages=pages, source_sha256=sha(__file__),
        reference_descriptors_sha256=sha(args.output / 'reference_descriptors.npz'),
        rejection_counts=dict(collections.Counter(r for row in records for r in row['reasons'])),
        identity_method='Original+black-border-free native image D4 pHash/dHash both sides; bothdist<=8 against any existing; pHash<=12 ORdHash<=12 against heldout/reserved. Source split filename roles only. Similarity is a quarantine reason, not proof of duplication or physical independence.',
        scope='Unused named author-train captures only. Existing final/heldout pixels used exclusively for identity descriptors, no GT/scoring/previews/training. Need ground-task whole-frame and object-crop review before any adoption.', elapsed_s=time.monotonic() - started)
    (args.output / 'audit.json').write_text(json.dumps(result, indent=2))
    (args.output / 'source.py').write_bytes(Path(__file__).read_bytes())
    print(json.dumps({k:result[k] for k in ['source_train_captures','retained_for_review','reference_images','rejection_counts','elapsed_s']}), flush=True)


if __name__ == '__main__':
    main()
