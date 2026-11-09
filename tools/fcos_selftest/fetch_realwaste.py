#!/usr/bin/env python3
"""Fetch the UCI author archive as quarantined image-classification data."""
import hashlib
import json
from pathlib import Path
import urllib.request
import zipfile

ROOT = Path(__file__).resolve().parents[2]


def main():
    output = ROOT / 'runtime/fcos_goal_20261108/realwaste_source'
    output.mkdir(exist_ok=True)
    manifest = output / 'download_manifest.json'
    if manifest.exists():
        raise FileExistsError(manifest)
    url = 'https://archive.ics.uci.edu/static/public/908/realwaste.zip'
    archive = output / 'realwaste.zip'
    if not archive.exists():
        request = urllib.request.Request(url, headers={'User-Agent': 'FCOS-dataset-provenance/1.0'})
        with urllib.request.urlopen(request, timeout=45) as response, archive.with_suffix('.part').open('wb') as stream:
            received = 0
            while True:
                chunk = response.read(1024 * 1024)
                if not chunk:
                    break
                stream.write(chunk)
                received += len(chunk)
                if received > 1024 ** 3:
                    raise ValueError('Unexpected source archive size')
                if received % (32 * 1024 ** 2) == 0:
                    print(json.dumps(dict(downloaded_bytes=received)), flush=True)
        archive.with_suffix('.part').replace(archive)
    with zipfile.ZipFile(archive) as source:
        if source.testzip() is not None:
            raise ValueError('Original archive CRC mismatch')
        rows = []
        for info in source.infolist():
            path = Path(info.filename)
            if path.is_absolute() or '..' in path.parts or info.file_size > 16 * 1024 ** 2:
                raise ValueError('Unexpected archive member')
            if not info.is_dir():
                rows.append(dict(member=info.filename, bytes=info.file_size, crc32=info.CRC))
    for name, link in [('uci_dataset.html', 'https://archive.ics.uci.edu/dataset/908/realwaste'),
                       ('author_readme.md', 'https://raw.githubusercontent.com/sam-single/realwaste/main/README.md')]:
        with urllib.request.urlopen(link, timeout=30) as response:
            (output / name).write_bytes(response.read())
    report = dict(downloaded=True, training_eligible=False, source='https://archive.ics.uci.edu/dataset/908/realwaste',
        source_doi='10.24432/C5SS4G', archive_url=url, archive_bytes=archive.stat().st_size,
        archive_sha256=hashlib.sha256(archive.read_bytes()).hexdigest(), archive_crc_checked=True,
        files=rows, annotation_type='Image-level material classification, no object bounding boxes.',
        license_metadata=dict(uci='CC BY4.0 displayed by original UCI dataset record',
            author_readme='CC BY-NC-SA4.0 displayed by author repository README; both source records preserved'),
        planned_use='Review train-only full-image classification regions for ROI refiner; no invented object boxes or metric positions.',
        scope='Download/provenance only. Requires fixed source roles, identities and visual task review before training admission.')
    manifest.write_text(json.dumps(report, indent=2))
    print(json.dumps({key: report[key] for key in ['archive_bytes', 'archive_sha256', 'annotation_type']}), flush=True)


if __name__ == '__main__':
    main()
