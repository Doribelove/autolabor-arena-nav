#!/usr/bin/env python3
"""Retry incomplete quarantined image transfers at the pinned mirror URL."""
import argparse
import concurrent.futures
import copy
import hashlib
import json
from pathlib import Path
import urllib.request

from PIL import Image, ImageOps


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--review', type=Path, required=True)
    args = parser.parse_args()
    root = args.review.resolve()
    path = root / 'manifest.json'
    original = path.read_bytes()
    manifest = json.loads(original)
    selection_path = root / 'selection.json'
    selection = json.loads(selection_path.read_bytes())
    if manifest['training_eligible'] or manifest['completed'] != manifest['selected']:
        raise ValueError('Expected a finished untrained download quarantine')
    if manifest['annotation_sha256'] != selection['annotation_sha256'] or manifest['mirror_revision'] != selection['mirror_revision']:
        raise ValueError('Original pinned selection differs')
    snapshot = root / 'before_retry_manifest.json'
    if snapshot.exists():
        raise FileExistsError(snapshot)
    snapshot.write_bytes(original)
    (root / 'retry_source.py').write_bytes(Path(__file__).read_bytes())
    selected = {row['id']: row for row in selection['rows']}
    failed = [row for row in manifest['downloads'] if not row.get('ok')]

    def fetch(record):
        result = copy.deepcopy(record)
        row = selected[record['image_id']]
        url = 'https://huggingface.co/datasets/pictograph/taco/resolve/' + manifest['mirror_revision'] + '/train/' + row['file_name'].replace('/', '_')
        for attempt in range(3):
            try:
                with urllib.request.urlopen(url, timeout=40) as response:
                    payload = response.read(32 * 1024 * 1024 + 1)
                    if len(payload) > 32 * 1024 * 1024:
                        raise ValueError('Unexpected image size')
                raw = root / 'raw' / ('%04d.jpg' % row['id'])
                raw.write_bytes(payload)
                with Image.open(raw) as image:
                    orientation = image.getexif().get(274, 1)
                    normalized = ImageOps.exif_transpose(image).convert('RGB')
                    if normalized.size != (row['width'], row['height']):
                        raise ValueError('Normalized image dimensions differ')
                    canonical = root / 'images' / ('taco_negative_%04d.png' % row['id'])
                    normalized.save(canonical)
                result.update(ok=True, url=url, raw_sha256=sha(raw), raw_bytes=len(payload),
                    canonical_path=str(canonical), canonical_sha256=sha(canonical),
                    width=row['width'], height=row['height'], original_orientation=orientation,
                    author_annotations=row['author_annotations'])
                return result
            except Exception as error:
                result['attempts'].append(dict(url=url, retry_attempt=attempt + 1, error=repr(error)))
        return result

    with concurrent.futures.ThreadPoolExecutor(max_workers=3) as pool:
        repaired = {row['image_id']: row for row in pool.map(fetch, failed)}
    manifest['downloads'] = [repaired.get(row['image_id'], row) for row in manifest['downloads']]
    manifest['downloaded'] = sum(row.get('ok', False) for row in manifest['downloads'])
    manifest['retry'] = dict(original_manifest_sha256=hashlib.sha256(original).hexdigest(),
        selection_sha256=sha(selection_path), script_sha256=sha(__file__), attempted=len(failed),
        recovered=sum(row.get('ok', False) for row in repaired.values()), workers=3,
        note='Only existing failed transfers retried; no replacement selection or split change.')
    temporary = root / 'manifest.tmp'
    temporary.write_text(json.dumps(manifest, indent=2))
    temporary.replace(path)
    print(json.dumps(dict(selected=manifest['selected'], downloaded=manifest['downloaded'], retry=manifest['retry'])))


if __name__ == '__main__':
    main()
