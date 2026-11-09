#!/usr/bin/env python3
"""Exercise only the newly reviewed25-photo addition, preserving the queued v17 verifier."""
import argparse
import hashlib
import json
from pathlib import Path

import verify_eyad_ground_training as original


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--checkpoint', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    manifest = json.loads((args.data / 'manifest.json').read_bytes())
    allowed = {r['file_name'] for r in manifest['records']}
    if len(allowed) != 25 or manifest['added_cigarette_training_boxes'] != 28:
        raise ValueError('Expected actual reviewed extra-source addition')
    base = original.ResolutionSamples
    class NewlyReviewedSamples(base):
        def __init__(self, *values, **kwargs):
            super().__init__(*values, **kwargs)
            self.rows = [row for row in self.rows if row['file_name'] in allowed]
    # Reuse the established real CUDA optimizer/unknown-background assertions;
    # the adapter selects the new records explicitly, rather than accidentally
    # reusing the first8 older eyad_ground photos. The old verifier file is not
    # edited because the pending v18 job pins its original source SHA.
    original.ResolutionSamples = NewlyReviewedSamples
    original.main()
    path = args.output / 'run.json'
    report = json.loads(path.read_bytes())
    observed = [name for row in report['records'] for name in row['images']]
    if len(observed) != 8 or len(set(observed)) != 8 or not set(observed) <= allowed:
        raise ValueError('Actual CUDA updates did not use8 newly added photos')
    sources = args.output / 'source_manifest.json'
    rows = json.loads(sources.read_bytes())
    relative = Path(__file__).resolve().relative_to(original.ROOT)
    rows.append(dict(path=str(relative), sha256=sha(__file__)))
    copied = args.output / 'source' / relative
    copied.parent.mkdir(parents=True, exist_ok=True)
    copied.write_bytes(Path(__file__).read_bytes())
    sources.write_text(json.dumps(rows, indent=2))
    report.update(source_manifest_sha256=sha(sources), extra_source_photos_exact=True,
        extra_manifest_sha256=sha(args.data / 'manifest.json'), wrapper_sha256=sha(__file__))
    path.write_text(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
