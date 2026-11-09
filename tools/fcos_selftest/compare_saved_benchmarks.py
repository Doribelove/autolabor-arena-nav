#!/usr/bin/env python3
"""Compare saved-input BPU benchmarks without treating them as live latency."""
import argparse
import hashlib
import json
from pathlib import Path


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--baseline', type=Path, required=True)
    parser.add_argument('--candidate', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    baseline = json.loads(args.baseline.read_bytes())
    candidate = json.loads(args.candidate.read_bytes())
    if baseline['groups'] != candidate['groups'] or baseline['warmup_groups'] != candidate['warmup_groups']:
        raise ValueError('Benchmark sample counts differ')
    for key in ['checkpoint_sha256']:
        if baseline[key] != candidate[key]:
            raise ValueError('Source checkpoint differs')
    for key in ['library_sha256', 'preprocessing', 'preprocessing_versions',
                'preprocess_workers', 'decoder', 'input_format', 'depth_used']:
        if baseline['actual_metadata'][key] != candidate['actual_metadata'][key]:
            raise ValueError('Worker setup differs: ' + key)
    before, after = baseline['samples'], candidate['samples']
    if len(before) != baseline['groups'] or len(after) != candidate['groups']:
        raise ValueError('Incomplete sample records')
    groups = []
    for old, new in zip(before, after):
        if old['identity'] != new['identity'] or old['source_images'] != new['source_images']:
            raise ValueError('Saved source groups differ')
        groups.append(dict(identity=old['identity'], source_images=old['source_images'],
            decoded_detections_exactly_equal=old['detections'] == new['detections']))
    hz_before, hz_after = baseline['four_view_groups_per_s'], candidate['four_view_groups_per_s']
    report = dict(baseline=str(args.baseline.resolve()), candidate=str(args.candidate.resolve()),
        source_sha256={str(path.resolve()): hashlib.sha256(path.read_bytes()).hexdigest()
                       for path in [args.baseline, args.candidate]},
        baseline_model_sha256=baseline['model_sha256'], candidate_model_sha256=candidate['model_sha256'],
        preprocessing_versions=candidate['actual_metadata']['preprocessing_versions'],
        preprocess_workers=candidate['actual_metadata']['preprocess_workers'],
        four_view_groups_per_s=dict(baseline=hz_before, candidate=hz_after,
            improvement_fraction=hz_after / hz_before - 1),
        host_call_ms=dict(baseline=baseline['host_call_ms'], candidate=candidate['host_call_ms']),
        vendor_infer_ms=dict(baseline=baseline['vendor_infer_ms'], candidate=candidate['vendor_infer_ms']),
        all_decoded_detections_exactly_equal=all(row['decoded_detections_exactly_equal'] for row in groups),
        groups=groups,
        scope='Same saved four-view requests and worker versions. Host JPEG encoding and SSH included; camera exposure synchronization, live capture, TF and map publication excluded. Decoded-result equality does not establish raw feature-tensor bitwise equality or independent detection accuracy.',
        script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    args.output.parent.mkdir(parents=True, exist_ok=True)
    if args.output.exists():
        raise FileExistsError(args.output)
    args.output.write_text(json.dumps(report, indent=2))
    print(json.dumps({key: report[key] for key in ['four_view_groups_per_s', 'all_decoded_detections_exactly_equal']}))


if __name__ == '__main__':
    main()
