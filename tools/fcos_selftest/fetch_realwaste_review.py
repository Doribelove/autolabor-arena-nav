#!/usr/bin/env python3
"""Freeze source roles, then fetch train-only material-region review samples."""
from concurrent.futures import ThreadPoolExecutor, as_completed
import collections
import hashlib
import json
from pathlib import Path
import re
import time
import urllib.parse
import urllib.request

from PIL import Image

ROOT = Path(__file__).resolve().parents[2]


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    output = ROOT / 'runtime/fcos_goal_20261108/realwaste_source'
    manifest_path = output / 'review_download.json'
    if manifest_path.exists():
        raise FileExistsError(manifest_path)
    tree = json.loads((output / 'git_tree.json').read_bytes())
    commit = tree['commit']
    if commit != '156e8e9154eeb163df30fcfd767f55b19633bb06':
        raise ValueError('Reference source revision changed')
    rows = []
    for row in tree['rows']:
        path = Path(row['path'])
        if len(path.parts) != 3 or path.parts[0] != 'RealWaste' or path.suffix.lower() != '.jpg':
            continue
        number = re.fullmatch(r'.+_(\d+)\.jpg', path.name)
        if not number:
            raise ValueError('Unknown source image identity')
        group = 'realwaste_%s_%03d' % (path.parts[1], (int(number.group(1)) - 1) // 20)
        bucket = int(hashlib.sha256(('fcos20261108_' + group).encode()).hexdigest()[:8], 16) % 100
        split = 'val' if bucket < 15 else 'test' if bucket < 30 else 'train'
        rows.append(dict(row, category=path.parts[1], group=group, proposed_split=split))
    if len(rows) != 4752:
        raise ValueError('Unexpected source inventory')
    plan = dict(source_commit=commit, source_tree_sha256=sha(output / 'git_tree.json'),
        roles_frozen_before_image_review=True, rows=rows, training_eligible=False,
        grouping='Category and20consecutive author filename numbers; fixed SHA group bucket15%val/15%test/70%train.',
        annotation_type='Original image-level material labels; no object bounding boxes.',
        caveat='Filename blocks do not establish physical-scene or object independence. No source-heldout preview or scoring.')
    plan_path = output / 'region_split_plan.json'
    if plan_path.exists() and json.loads(plan_path.read_bytes()) != plan:
        raise ValueError('Preserve already frozen source roles')
    plan_path.write_text(json.dumps(plan, indent=2))
    selected = []
    quotas = {'Paper': 64, 'Plastic': 16, 'Cardboard': 16, 'Metal': 16, 'Glass': 16, 'Vegetation': 16}
    for category, quota in quotas.items():
        candidates = sorted((row for row in rows if row['category'] == category and row['proposed_split'] == 'train'),
            key=lambda row: hashlib.sha256(row['path'].encode()).hexdigest())
        groups, count = collections.Counter(), 0
        for row in candidates:
            if count == quota:
                break
            if groups[row['group']] >= 4:
                continue
            groups[row['group']] += 1
            selected.append(row)
            count += 1
        if count != quota:
            raise ValueError('Insufficient distinct training groups for ' + category)
    (output / 'region_selection.json').write_text(json.dumps(selected, indent=2))
    def fetch(row):
        path = output / 'review_images' / Path(row['path']).relative_to('RealWaste')
        path.parent.mkdir(parents=True, exist_ok=True)
        url = 'https://raw.githubusercontent.com/sam-single/realwaste/' + commit + '/' + urllib.parse.quote(row['path'])
        for attempt in range(3):
            try:
                if not path.exists():
                    with urllib.request.urlopen(url, timeout=35) as response:
                        content = response.read(16 * 1024 ** 2 + 1)
                    if len(content) > 16 * 1024 ** 2:
                        raise ValueError('Unexpected image size')
                    path.with_suffix('.part').write_bytes(content)
                    path.with_suffix('.part').replace(path)
                content = path.read_bytes()
                if hashlib.sha1(('blob %d\0' % len(content)).encode() + content).hexdigest() != row['git_blob_sha1']:
                    raise ValueError('Downloaded pixels differ from pinned author blob')
                with Image.open(path) as image:
                    size = image.size
                    if size != (524, 524) or image.getexif().get(274, 1) != 1:
                        raise ValueError('Unexpected native dimensions/orientation')
                with Image.open(path) as image:
                    image.verify()
                return dict(row, file_name=str(path.relative_to(output)), sha256=sha(path), width=size[0], height=size[1],
                    bytes=path.stat().st_size, url=url, ok=True, annotation_scope='Whole-image material classification region; not an object GT box.')
            except Exception as error:
                if attempt == 2:
                    return dict(row, url=url, ok=False, error=repr(error))
                time.sleep(attempt + 1)
    completed = []
    with ThreadPoolExecutor(max_workers=6) as pool:
        for future in as_completed([pool.submit(fetch, row) for row in selected]):
            completed.append(future.result())
            if len(completed) % 16 == 0:
                print(json.dumps(dict(completed=len(completed), selected=len(selected), ok=sum(row['ok'] for row in completed))), flush=True)
    report = dict(source='https://github.com/sam-single/realwaste', commit=commit,
        source_doi='10.24432/C5SS4G', uci_reference='https://archive.ics.uci.edu/dataset/908/realwaste',
        source_license='Author README: CC BY-NC-SA4.0. Original attribution must accompany derived data.',
        source_plan_sha256=sha(plan_path), source_tree_sha256=sha(output / 'git_tree.json'),
        files=sorted(completed, key=lambda row: row['path']), selected=len(selected), downloaded=sum(row['ok'] for row in completed),
        training_eligible=False, full_uci_archive_verified=False,
        scope='Pinned author train-role samples only, for visual review of full-image material classification regions. No fabricated object labels or training admission.')
    manifest_path.write_text(json.dumps(report, indent=2))
    if report['downloaded'] != report['selected']:
        raise RuntimeError('Some training samples failed; inspect saved per-file errors')
    print(json.dumps({key: report[key] for key in ['selected', 'downloaded', 'training_eligible']}), flush=True)


if __name__ == '__main__':
    main()
