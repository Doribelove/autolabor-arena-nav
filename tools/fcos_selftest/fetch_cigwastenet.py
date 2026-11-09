#!/usr/bin/env python3
"""Download a pinned author archive and extract original train files only."""
import hashlib
import json
from pathlib import Path
import urllib.request
import zipfile

ROOT = Path(__file__).resolve().parents[2]
COMMIT = '7e633c9b8a1d174b1606518524c37e88945a8220'
REPOSITORY = 'KabirAhmad4/Intelligent-Cigarette-Butt-Detection-and-Localization-Using-YOLOv8-Detection'


def main():
    output = ROOT / 'runtime/fcos_goal_20261108/cigwastenet_source'
    tree = json.loads((output / 'tree.json').read_bytes())
    if tree['commit'] != COMMIT:
        raise ValueError('Author tree changed')
    blobs = {row['path']: row['git_blob_sha1'] for row in tree['rows']}
    archive = output / ('source_' + COMMIT + '.zip')
    url = 'https://codeload.github.com/' + REPOSITORY + '/zip/' + COMMIT
    if not archive.exists():
        temporary = archive.with_suffix('.part')
        request = urllib.request.Request(url, headers={'User-Agent': 'FCOS-dataset-provenance/1.0'})
        with urllib.request.urlopen(request, timeout=45) as response, temporary.open('wb') as stream:
            received = 0
            while True:
                chunk = response.read(1024 * 1024)
                if not chunk:
                    break
                stream.write(chunk)
                received += len(chunk)
                if received > 512 * 1024 ** 2:
                    raise ValueError('Unexpected archive size')
                if received % (16 * 1024 ** 2) == 0:
                    print(json.dumps(dict(downloaded_bytes=received)), flush=True)
        temporary.replace(archive)
    train = output / 'author_train'
    train.mkdir(exist_ok=True)
    rows = []
    with zipfile.ZipFile(archive) as source:
        if source.testzip() is not None:
            raise ValueError('ZIP CRC check failed')
        for info in source.infolist():
            parts = Path(info.filename).parts
            if len(parts) < 2 or info.is_dir():
                continue
            relative = Path(*parts[1:])
            if relative.is_absolute() or '..' in relative.parts or info.file_size > 16 * 1024 ** 2:
                raise ValueError('Unexpected archive member')
            name = str(relative)
            if not (name.startswith('dataset/CigWasteNet.yolov8-obb/train/') or name in [
                'LICENSE', 'README.md', 'dataset/CigWasteNet.yolov8-obb/data.yaml',
                'dataset/CigWasteNet.yolov8-obb/README.roboflow.txt', 'dataset/CigWasteNet.yolov8-obb/README.dataset.txt']):
                continue
            content = source.read(info)
            git_sha = hashlib.sha1(('blob %d\0' % len(content)).encode() + content).hexdigest()
            if blobs.get(name) != git_sha:
                raise ValueError('Archive member differs from pinned Git tree: ' + name)
            destination = train / relative
            destination.parent.mkdir(parents=True, exist_ok=True)
            if destination.exists() and destination.read_bytes() != content:
                raise ValueError('Preserve existing source file: ' + name)
            destination.write_bytes(content)
            rows.append(dict(path=str(destination.relative_to(output)), source_path=name, bytes=len(content),
                sha256=hashlib.sha256(content).hexdigest(), git_blob_sha1=git_sha))
    images = [row for row in rows if '/train/images/' in row['source_path']]
    labels = [row for row in rows if '/train/labels/' in row['source_path']]
    if len(images) != 1508 or len(labels) != 1508:
        raise ValueError('Author training split is incomplete')
    report = dict(downloaded=True, training_eligible=False, repository='https://github.com/' + REPOSITORY,
        commit=COMMIT, archive_url=url, archive_bytes=archive.stat().st_size,
        archive_sha256=hashlib.sha256(archive.read_bytes()).hexdigest(), archive_crc_checked=True,
        train_images=len(images), train_labels=len(labels), files=rows,
        license_file='author_train/LICENSE',
        scope='Pinned original author train split extracted and matched to Git blob identities. Author val/test remain unextracted. Requires box parsing, class review and cross-dataset identity/scene screening before any training admission.')
    (output / 'download_manifest.json').write_text(json.dumps(report, indent=2))
    print(json.dumps({key: report[key] for key in ['archive_bytes', 'archive_sha256', 'train_images', 'train_labels']}), flush=True)


if __name__ == '__main__':
    main()
