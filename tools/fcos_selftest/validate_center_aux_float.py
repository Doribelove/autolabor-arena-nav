#!/usr/bin/env python3
"""Actual fixed-val auxiliary-head predictions and independent COCO audit."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

import cv2
import torch

from native_center_aux import CenterAuxHead
from train_center_aux import evaluate
from train_native import Samples


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--cache', type=Path, required=True)
    parser.add_argument('--checkpoint', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    torch.set_num_threads(4)
    cv2.setNumThreads(1)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    started = time.monotonic()
    checkpoint_sha = sha(args.checkpoint)
    snapshot = torch.load(str(args.checkpoint), map_location='cpu')
    manifest = json.loads((args.cache / 'manifest.json').read_bytes())
    contract = json.loads((args.cache / 'contract.json').read_bytes())
    if (snapshot['model_kind'] != 'fcos_small_center_aux_v1' or not snapshot['fit_completed']
            or manifest['status'] != 'complete'
            or not manifest['validation_inputs_and_original_detections_exact']
            or snapshot['cache_manifest_sha256'] != sha(args.cache / 'manifest.json')
            or manifest['contract_sha256'] != sha(args.cache / 'contract.json')
            or manifest['index_sha256'] != sha(args.cache / 'index.jsonl')):
        raise ValueError('Expected an actually trained head and exact frozen validation features')
    data = Path(contract['data'])
    if sha(data / 'manifest.json') != contract['data_manifest_sha256']:
        raise ValueError('Source training/evaluation identity differs')
    for name, digest in contract['protected_split_sha256'].items():
        if sha(data / name) != digest:
            raise ValueError('Protected annotation identity changed')
    entries = [json.loads(line) for line in (args.cache / 'index.jsonl').read_text().splitlines()]
    records = [row for row in entries if row['split'] == 'val']
    if len(records) != manifest['validation_images']:
        raise ValueError('Incomplete actual fixed-validation cache')
    for row in records:
        if sha(args.cache / row['feature_file']) != row['feature_sha256']:
            raise ValueError('Actual validation feature changed')
    dataset = Samples(data, 'val')
    if [row['file_name'] for row in records] != [row['file_name'] for row in dataset.rows]:
        raise ValueError('Validation row order differs')
    args.output.mkdir(parents=True, exist_ok=False)
    head = CenterAuxHead().cuda().eval()
    head.load_state_dict(snapshot['state_dict'], strict=True)
    results, predictions = evaluate(head, args.cache, records, dataset)
    if sha(args.checkpoint) != checkpoint_sha:
        raise ValueError('Checkpoint changed during actual inference; use immutable epoch snapshot')
    for mode, values in predictions.items():
        path = args.output / (mode + '_predictions.json')
        path.write_text(json.dumps(values))
        (args.output / (mode + '_metrics.json')).write_text(json.dumps(results[mode], indent=2))
        with (args.output / (mode + '_coco.log')).open('w') as log:
            subprocess.run([sys.executable, str(Path(__file__).with_name('audit_operating_points.py')),
                '--annotations', str(data / 'instances_val.json'), '--predictions', str(path),
                '--output', str(args.output / (mode + '_coco.json'))],
                check=True, stdout=log, stderr=subprocess.STDOUT)
        # Only four-class predictions retained by the actual merge are compared.
        # Their old detector, boxes and confidence are untouched by this head.
        for original, merged in zip(records, values):
            expected = [row for row in original['original_predictions'] if row['class_id'] not in [0, 1]]
            actual = [row for row in merged if row['class_id'] not in [0, 1]]
            if expected != actual:
                raise ValueError('Original nonfocus predictions changed')
    sources = [Path(__file__), Path(__file__).with_name('native_center_aux.py'),
        Path(__file__).with_name('train_center_aux.py'), Path(__file__).with_name('audit_operating_points.py')]
    result = dict(status='complete', epoch=snapshot['epoch'], checkpoint_path=str(args.checkpoint.resolve()),
        checkpoint_sha256=checkpoint_sha, cache_manifest_sha256=sha(args.cache / 'manifest.json'),
        source_sha256={str(path.resolve()): sha(path) for path in sources},
        validation_images=len(records), all_other_four_predictions_exact=True,
        modes={mode: json.loads((args.output / (mode + '_coco.json')).read_bytes()) for mode in predictions},
        elapsed_s=time.monotonic() - started,
        scope='Actual CUDA auxiliary inference on original FP32 frozen features; fixed166val, source-supervised COCO. Original FCOS detections exact. No final test, quantization, capture/TF/map, vehicle GT or production selection.')
    (args.output / 'validation.json').write_text(json.dumps(result, indent=2))
    for path in sources:
        (args.output / path.name).write_bytes(path.read_bytes())
    print(json.dumps(dict(status='complete', epoch=snapshot['epoch'], elapsed_s=result['elapsed_s'],
        focus_ap50={mode: {name: report['per_class'][name]['coco_ap50'] for name in ['cigarette', 'paper']}
                    for mode, report in result['modes'].items()})), flush=True)


if __name__ == '__main__':
    main()
