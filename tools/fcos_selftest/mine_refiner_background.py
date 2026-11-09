#!/usr/bin/env python3
"""Mine classifier-only negatives from reviewed, train-only task-absent scenes.

Predicted boxes select image regions; they never become detection GT. Admission
of these classifier regions is recorded separately after viewing the crops.
"""
import argparse
import collections
import hashlib
import json
from pathlib import Path
import time

import cv2
import numpy as np
from PIL import Image, ImageDraw
import torch

from native_float import build_model, checkpoint_with_metadata
from train_native import nv12_tensor, ROOT
from surround.fcos_decode import decode


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


@torch.no_grad()
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--checkpoint', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    data = args.data.resolve()
    manifest = json.loads((data / 'manifest.json').read_bytes())
    if not manifest['training_eligible'] or manifest['known_negative_classes'] != [0, 1, 4]:
        raise ValueError('Expected reviewed task-absence training source')
    for name, digest in manifest['preserved_split_sha256'].items():
        if sha(data / name) != digest:
            raise ValueError('Protected evaluation identity changed')
    if sha(manifest['review']) != manifest['review_sha256']:
        raise ValueError('Source scene review changed')
    document = json.loads((data / 'instances_train.json').read_bytes())
    rows = {row['file_name']: row for row in document['images']}
    annotated = {row['image_id'] for row in document['annotations']}
    selected = []
    for source in manifest['records']:
        row = rows[source['file_name']]
        if (row['source'] != 'taco_natural_negative' or row['supervised_classes'] != [0, 1, 4]
                or row['id'] in annotated or sha(data / row['file_name']) != source['sha256']):
            raise ValueError('Expected unchanged, known task-absent train photo')
        selected.append((row, source))
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    (output / 'source.py').write_bytes(Path(__file__).read_bytes())
    cv2.setNumThreads(1)
    torch.set_num_threads(4)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    state, metadata = checkpoint_with_metadata(args.checkpoint)
    model = build_model(ROOT / 'runtime/fcos_selftest_20261107/Heal-main', architecture=metadata['architecture'])
    model.load_state_dict(state, strict=True)
    model.cuda().eval()
    size = 1280
    proposals, candidates = [], []
    start = time.monotonic()
    for index, (row, source) in enumerate(selected):
        image = cv2.imread(str(data / row['file_name']))
        if image is None or image.shape[:2] != (row['height'], row['width']):
            raise ValueError('Source image geometry changed')
        height, width = image.shape[:2]
        scale = min(size / width, size / height)
        rw, rh = round(width * scale), round(height * scale)
        canvas = np.zeros((size, size, 3), np.uint8)
        canvas[:rh, :rw] = cv2.resize(image, (rw, rh), interpolation=cv2.INTER_LINEAR)
        inputs = nv12_tensor(canvas)[None].cuda()
        outputs = model({'img': inputs})
        raw = [value[0].float().cpu().numpy() for group in outputs for value in group]
        decoded = decode(raw, min_confidence=.05, strides=tuple(model.head.out_strides), input_size=size)
        actual = []
        for detection in decoded:
            box = np.asarray(detection['bbox_model_px'], dtype=np.float64)
            box[[0, 2]] = np.clip(box[[0, 2]], 0, rw) / (rw / width)
            box[[1, 3]] = np.clip(box[[1, 3]], 0, rh) / (rh / height)
            actual.append(dict(detection, bbox_original=box.tolist()))
        proposals.append(dict(file_name=row['file_name'], image_sha256=source['sha256'],
            tensor_sha256=hashlib.sha256(inputs.cpu().numpy().tobytes()).hexdigest(), predictions=actual))
        # At most one region per proposed focus class, fixed before review.
        # This bounds near-duplicate background crops without changing FCOS.
        for category in [0, 1]:
            eligible = [p for p in actual if p['class_id'] == category and p['confidence'] >= .15
                and min(p['bbox_original'][2] - p['bbox_original'][0],
                        p['bbox_original'][3] - p['bbox_original'][1]) >= 8]
            if not eligible:
                continue
            chosen = max(eligible, key=lambda p: p['confidence'])
            candidates.append(dict(review_id=len(candidates), file_name=row['file_name'],
                sha256=source['sha256'], width=width, height=height, group=row['group'],
                bbox_xyxy=chosen['bbox_original'], proposed_class=category,
                proposed_confidence=chosen['confidence'], target=2, source='reviewed_taco_background_region',
                region_kind='known_task_absent_proposal_region', gt_object_box=False,
                provenance=dict(original_image_id=source['original_image_id'], source_url=source['source_url'],
                    original_author_annotations=source['author_annotations'],
                    absence_basis='Author annotations plus completed train-photo review; only focus absence asserted.',
                    source_review=manifest['review'], source_review_sha256=manifest['review_sha256'])))
        if index % 20 == 0:
            print(json.dumps(dict(train_image=index, candidate_regions=len(candidates), elapsed_s=time.monotonic() - start)), flush=True)
    pages = []
    for first in range(0, len(candidates), 16):
        canvas = Image.new('RGB', (1280, 1120), 'white')
        draw = ImageDraw.Draw(canvas)
        for offset, row in enumerate(candidates[first:first + 16]):
            x, y = offset % 4 * 320, offset // 4 * 280
            original = Image.open(data / row['file_name']).convert('RGB')
            left, top, right, bottom = row['bbox_xyxy']
            side = max(24, max(right - left, bottom - top) * 1.8)
            cx, cy = (left + right) / 2, (top + bottom) / 2
            bounds = (int(cx - side / 2), int(cy - side / 2), int(cx + side / 2), int(cy + side / 2))
            patch = original.crop(bounds)
            overlay = ImageDraw.Draw(patch)
            overlay.rectangle([left - bounds[0], top - bounds[1], right - bounds[0], bottom - bounds[1]], outline='red', width=max(1, patch.width // 150))
            patch.thumbnail((312, 244))
            canvas.paste(patch, (x, y + 30))
            draw.text((x + 4, y + 3), '#%03d %s %.3f' % (row['review_id'], ['cig', 'paper'][row['proposed_class']], row['proposed_confidence']), fill='black')
        name = 'review_%02d.jpg' % (first // 16)
        canvas.save(output / name, quality=94)
        pages.append(dict(file_name=name, sha256=sha(output / name), review_ids=[row['review_id'] for row in candidates[first:first + 16]]))
    (output / 'proposals.json').write_text(json.dumps(proposals))
    report = dict(data=str(data), data_manifest_sha256=sha(data / 'manifest.json'),
        source_review_sha256=manifest['review_sha256'], checkpoint=metadata, checkpoint_sha256=sha(args.checkpoint),
        source_sha256=sha(__file__), source_model_sha256=sha(Path(__file__).with_name('native_float.py')),
        protected_split_sha256=manifest['preserved_split_sha256'], source_train_images=len(selected),
        proposals_sha256=sha(output / 'proposals.json'), records=candidates, pages=pages,
        candidate_counts=dict(collections.Counter(row['proposed_class'] for row in candidates)),
        rules=dict(input_size=size, minimum_score=.15, minimum_native_short_side=8,
            maximum_per_source_proposed_class=1, review_context=1.8),
        environment=dict(torch=torch.__version__, opencv=cv2.__version__, numpy=np.__version__),
        elapsed_s=time.monotonic() - start, training_eligible=False,
        scope='Train-only FCOS proposal selection. Regions require explicit crop review before classifier admission. Not object GT, no changes to detector GT or evaluation files.')
    (output / 'audit.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(dict(candidate_regions=len(candidates), review_pages=len(pages), elapsed_s=report['elapsed_s'])), flush=True)


if __name__ == '__main__':
    main()
