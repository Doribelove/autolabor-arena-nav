#!/usr/bin/env python3
"""Use actual saved floating outputs to test fixed six-way competition recipes."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

import numpy as np

from evaluate_bpu_saved import source_predictions
from closed_fcos_decode import decode_closed
from train_native import ROOT, CLASSES

WORK = ROOT / 'runtime/fcos_goal_20261108'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    started = time.monotonic()
    raw_root = WORK / 'candidate_geometry_audit'
    reference_root = WORK / 'six_v4_1280_pruned_validation'
    diagnosis = json.loads((raw_root / 'diagnosis.json').read_bytes())
    reference_job = json.loads((reference_root / 'job.json').read_bytes())
    float_reference = json.loads((reference_root / 'float_predictions.json').read_bytes())
    actual_weights = diagnosis['base_checkpoint']['sha256']
    if actual_weights != reference_job['profile']['deployment']['checkpoint_sha256']:
        raise ValueError('Expected the same immutable main model')
    traces, source_rows = diagnosis['trace'], reference_job['images']
    if len(traces) != len(source_rows) or len(traces) != 166:
        raise ValueError('Complete actual fixed-validation tensors required')
    predictions = dict(original_control=[], argmax_only=[], probability_weighted=[])
    differences = []
    for i, (trace, source, expected) in enumerate(zip(traces, source_rows, float_reference)):
        path = raw_root / trace['raw_file']
        if trace['file_name'] != source['file_name'] or sha(path) != trace['raw_sha256']:
            raise ValueError('Actual saved output/source identity changed')
        cached = np.load(path)
        raw = [cached['fcos_%02d' % j] for j in range(15)]
        original = source_predictions(raw, source['geometry'], (8, 16, 32, 64, 128), 1280)
        key = lambda p: (p['class_id'], -p['confidence'])
        a, b = sorted(original, key=key), sorted(expected, key=key)
        count_difference = len(a) != len(b) or [p['class_id'] for p in a] != [p['class_id'] for p in b]
        score = box = None
        if not count_difference:
            score = max([abs(x['confidence'] - y['confidence']) for x,y in zip(a,b)] or [0.])
            box = max([float(np.max(np.abs(np.asarray(x['bbox_original']) - y['bbox_original']))) for x,y in zip(a,b)] or [0.])
        differences.append(dict(file_name=source['file_name'], count_or_class_difference=count_difference,
            max_score_difference=score, max_box_difference_px=box))
        predictions['original_control'].append(original)
        for name in ['argmax_only', 'probability_weighted']:
            output = decode_closed(raw, probability_weighted=name == 'probability_weighted')
            result = []
            for value in output:
                box = np.asarray(value['bbox_model_px'])
                geometry = source['geometry']
                box[[0, 2]] = np.clip(box[[0, 2]] / geometry['scale_x'], 0, geometry['width'])
                box[[1, 3]] = np.clip(box[[1, 3]] / geometry['scale_y'], 0, geometry['height'])
                if box[2] > box[0] and box[3] > box[1]:
                    result.append(dict(class_id=value['class_id'], class_name=CLASSES[value['class_id']],
                        is_trash=value['class_id'] != 5, confidence=value['confidence'], bbox_original=box.tolist()))
            predictions[name].append(result)
        if i % 30 == 0:
            print(json.dumps(dict(image=i, elapsed_s=time.monotonic() - started)), flush=True)
    annotation = WORK / 'data_v19_eyad_extra/instances_val.json'
    retention = json.loads((ROOT / 'config/fcos_optimization_goal.json').read_bytes())['current_baseline']['validation_ap50']
    results = {}
    for name, values in predictions.items():
        path = args.output / (name + '_predictions.json')
        path.write_text(json.dumps(values))
        report_path = args.output / (name + '_coco.json')
        with (args.output / (name + '_coco.log')).open('w') as log:
            subprocess.run([sys.executable, str(Path(__file__).with_name('audit_operating_points.py')),
                '--annotations', str(annotation), '--predictions', str(path), '--output', str(report_path)],
                stdout=log, stderr=subprocess.STDOUT, check=True)
        report = json.loads(report_path.read_bytes())['per_class']
        ap = {n:r['coco_ap50'] for n,r in report.items()}
        results[name] = dict(ap50=ap, preserves_other_four=all(ap[n] >= retention[n] - .03 for n in ['leaf','stone','bottle','person']))
    result = dict(results=results, source_sha256={str(path.resolve()):sha(path) for path in [Path(__file__),
        Path(__file__).with_name('closed_fcos_decode.py')]}, original_reference_differences=differences,
        actual_raw_diagnosis_sha256=sha(raw_root / 'diagnosis.json'), annotations_sha256=sha(annotation),
        elapsed_s=time.monotonic() - started,
        recipe='Two fixed candidates: per-anchor argmax or sqrt(sigmoid maxlogit * center) times six-way softmax winner probability. Original sigmoid gate.05 kept; per-leveltop1000/cap100/class-agnostic NMS.6. No newly fitted parameter or final-confidence truncation before AP.',
        scope='All166 actual saved CUDA main15 outputs, no auxiliary/ROI head, fixed val only. Public detection AP, not BPU speed, final-test or vehicle acceptance. Original production decoder untouched.')
    (args.output / 'comparison.json').write_text(json.dumps(result, indent=2))
    for path in [Path(__file__), Path(__file__).with_name('closed_fcos_decode.py')]:
        (args.output / path.name).write_bytes(path.read_bytes())
    print(json.dumps(results), flush=True)


if __name__ == '__main__':
    main()
