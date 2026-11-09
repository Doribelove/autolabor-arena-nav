#!/usr/bin/env python3
"""Validation-only proposal gating using already measured classifier outputs.

Reuses individual real BPU timings to sum the selected tasks, not to invent a
new frame or capture-to-map measurement. The detector remains the float oracle.
"""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import subprocess
import sys

import numpy as np


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def summary(values):
    return dict(median=float(np.median(values)), p95=float(np.percentile(values, 95)), maximum=float(max(values)))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--validation', type=Path, required=True)
    parser.add_argument('--evaluation', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    report = json.loads((args.validation / 'comparison.json').read_bytes())
    prepared = json.loads((args.evaluation / 'evaluation.json').read_bytes())
    results = json.loads((args.validation / 'bpu_results.json').read_bytes())
    source = json.loads((args.validation / 'predictions.json').read_bytes())
    annotations = args.evaluation / 'instances_val.json'
    if (report['model_sha256'] != results['model_sha256'] or
        report['input_sha256'] != prepared['nv12_sha256'] or
        report['evaluation_report_sha256'] != sha(args.evaluation / 'evaluation.json') or
        prepared['annotations_sha256'] != sha(annotations)):
        raise ValueError('Expected identical real board outputs, ROI identities and fixed validation')
    if len(prepared['rows']) != len(results['timings']) or len(source) != prepared['images']:
        raise ValueError('Incomplete saved inference')
    timing = {}
    for row, value in zip(prepared['rows'], results['timings']):
        key = (row['image_index'], row['proposal_index'])
        detection = source[key[0]][key[1]]
        if (detection['bbox_original'] != row['bbox_original'] or
            detection['original_confidence'] != row['original_confidence'] or
            detection['class_id'] != row['class_id']):
            raise ValueError('Proposal index/content alignment changed')
        timing[key] = value['vendor_infer_ms']
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    (output / 'source.py').write_bytes(Path(__file__).read_bytes())
    experiments = []
    for gate in [.05, .1, .2, .3, .4]:
        for maximum in [0, 8, 16, 32]:
            name = 'gate_%03d_cap_%d' % (round(gate * 100), maximum)
            directory = output / name
            directory.mkdir()
            predictions, counts, times = [], [], []
            for image_index, detections in enumerate(source):
                candidates = sorted((index for index, detection in enumerate(detections)
                    if detection['class_id'] in [0, 1] and (image_index, index) in timing and
                    detection['original_confidence'] >= gate),
                    key=lambda index: (-detections[index]['original_confidence'], index))
                if maximum:
                    candidates = candidates[:maximum]
                keep = set(candidates)
                refined = [copy.deepcopy(detection) for index, detection in enumerate(detections)
                    if detection['class_id'] not in [0, 1] or index in keep]
                if ([row for row in detections if row['class_id'] not in [0, 1]] !=
                    [row for row in refined if row['class_id'] not in [0, 1]]):
                    raise ValueError('Unselected class changed')
                predictions.append(refined)
                counts.append(len(keep))
                times.append(sum(timing[image_index, index] for index in candidates))
            path = directory / 'predictions.json'
            path.write_text(json.dumps(predictions))
            command = [sys.executable, str(Path(__file__).with_name('audit_operating_points.py')),
                '--annotations', str(annotations), '--predictions', str(path), '--output', str(directory / 'coco.json')]
            with (directory / 'coco.log').open('w') as log:
                subprocess.run(command, stdout=log, stderr=subprocess.STDOUT, check=True)
            coco = json.loads((directory / 'coco.json').read_bytes())
            row = dict(name=name, original_score_gate=gate, maximum_rois=maximum or None,
                total_rois=sum(counts), roi_count_per_image=summary(counts),
                sum_selected_actual_vendor_ms_per_image=summary(times),
                coco_ap50={key: value['coco_ap50'] for key, value in coco['per_class'].items()},
                focus_operating={key: coco['per_class'][key]['operating'] for key in ['cigarette', 'paper']},
                other_four_predictions_exactly_unchanged=True, predictions_sha256=sha(path),
                coco_report_sha256=sha(directory / 'coco.json'))
            experiments.append(row)
            print(json.dumps({key: row[key] for key in ['name', 'total_rois', 'sum_selected_actual_vendor_ms_per_image', 'coco_ap50']}), flush=True)
    final = dict(source_bpu_model_sha256=report['model_sha256'],
        source_predictions_sha256=sha(args.validation / 'predictions.json'),
        source_bpu_results_sha256=sha(args.validation / 'bpu_results.json'),
        source_evaluation_sha256=sha(args.evaluation / 'evaluation.json'),
        annotations_sha256=sha(annotations), images=len(source), experiments=experiments,
        scope='Validation-only gating of existing float-FCOS proposals scored by actual BPU refiner. Selected task timings are sums of original real per-ROI measurements, not new frame/throughput measurements. No main-detector quantization, crop/decode timing, final-test scoring or production selection.')
    (output / 'comparison.json').write_text(json.dumps(final, indent=2))


if __name__ == '__main__':
    main()
