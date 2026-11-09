#!/usr/bin/env python3
"""Exact streamed NV12 and folded float reference for the six-way BPU head."""
import argparse
import copy
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

import cv2
import numpy as np
import torch

from fcos_cascade_ops import prepare_roi
from fit_six_class_refiner import unique_objects
from load_six_residual import load_folded_refiner
from native_refiner import crop_tensor
from train_native import CLASSES


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def expand(payload, size=224):
    data = np.frombuffer(payload, dtype=np.uint8)
    y = data[:size * size].reshape(size, size)
    uv = data[size * size:].reshape(size // 2, size // 2, 2)
    u, v = [uv[:, :, i].repeat(2, 0).repeat(2, 1) for i in range(2)]
    return (np.stack([y, u, v]).astype(np.float32) - 128.) / 128.


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--compile-job', type=Path, required=True)
    parser.add_argument('--cache', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    torch.set_num_threads(4)
    cv2.setNumThreads(1)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    job = json.loads((args.compile_job / 'job.json').read_bytes())
    cache = json.loads((args.cache / 'manifest.json').read_bytes())
    checkpoint = args.compile_job / 'export/full_float_model.pt'
    if job['checkpoint_sha256'] != sha(checkpoint) or cache['data_manifest_sha256'] != job['data_manifest_sha256']:
        raise ValueError('Actual floating network and frozen input source differ')
    if cache['status'] != 'complete' or cache['index_sha256'] != sha(args.cache / 'index.jsonl'):
        raise ValueError('Complete actual fixed-validation feature cache required')
    data = Path(cache['data'])
    for name, digest in cache['protected_split_sha256'].items():
        if sha(data / name) != digest:
            raise ValueError('Protected evaluation identity changed')
    records = [json.loads(line) for line in (args.cache / 'index.jsonl').read_text().splitlines()]
    model, saved = load_folded_refiner(checkpoint)
    model.cuda().eval()
    args.output.mkdir(parents=True, exist_ok=False)
    rows, predictions, checksum, controls = [], [], hashlib.sha256(), []
    with (args.output / 'inputs.nv12').open('wb') as stream, torch.no_grad():
        for image_index, row in enumerate(records):
            path = data / row['file_name']
            if sha(path) != row['image_sha256'] or sha(args.cache / row['features']) != row['feature_sha256']:
                raise ValueError('Saved actual source pixels/features changed')
            image = cv2.imread(str(path))
            features = torch.from_numpy(np.load(args.cache / row['features'])['features']).cuda()
            outputs = []
            for first in range(0, len(features), 32):
                outputs.extend(model.classifier(features[first:first + 32]).flatten(1).cpu().tolist())
            updated = copy.deepcopy(row['proposals'])
            valid = set(row['valid_indices'])
            for i, value in enumerate(updated):
                if i not in valid:
                    value['confidence'] = 0.
            for proposal_index, logits in zip(row['valid_indices'], outputs):
                proposal = updated[proposal_index]
                payload = prepare_roi(image, proposal['bbox_original'], context=1.4)
                array = expand(payload)
                expected = crop_tensor(image, proposal['bbox_original'], context=1.4).numpy()
                if not np.array_equal(array, expected):
                    raise ValueError('Streamed NV12 differs from actual floating crop pixels')
                # Spread full-network CUDA controls over independent images.
                if proposal_index == row['valid_indices'][0] and image_index % 30 == 0:
                    actual = model(torch.from_numpy(array)[None].cuda()).cpu().numpy()[0]
                    np.testing.assert_allclose(actual, logits, atol=1e-4, rtol=1e-4)
                    controls.append(dict(image_index=image_index, proposal_index=proposal_index,
                        full_cuda_cached_logits_max_abs=float(np.max(np.abs(actual - logits)))))
                probability = np.exp(np.asarray(logits) - max(logits))
                probability /= probability.sum()
                category = int(probability.argmax())
                rows.append(dict(image_index=image_index, proposal_index=proposal_index,
                    source_image_sha256=row['image_sha256'], nv12_sha256=hashlib.sha256(payload).hexdigest(),
                    bbox_original=proposal['bbox_original'], original_class_id=proposal['class_id'],
                    original_confidence=proposal['confidence'], float_logits=logits, float_probabilities=probability.tolist()))
                stream.write(payload)
                checksum.update(payload)
                proposal.update(detector_class_id=proposal['class_id'], detector_confidence=proposal['confidence'],
                    class_id=category, class_name=CLASSES[category], is_trash=category != 5,
                    six_class_probabilities=probability.tolist(), confidence=float(proposal['confidence'] * probability[category]))
            predictions.append(unique_objects(updated))
            if image_index % 25 == 0:
                print(json.dumps(dict(image=image_index, rois=len(rows))), flush=True)
    prediction = args.output / 'float_predictions.json'
    prediction.write_text(json.dumps(predictions))
    os.link(data / 'instances_val.json', args.output / 'instances_val.json')
    with (args.output / 'float_coco.log').open('w') as log:
        subprocess.run([sys.executable, str(Path(__file__).with_name('audit_operating_points.py')),
            '--annotations', str(args.output / 'instances_val.json'), '--predictions', str(prediction),
            '--output', str(args.output / 'float_coco.json')], check=True, stdout=log, stderr=subprocess.STDOUT)
    source_proposals = [row['proposals'] for row in records]
    (args.output / 'source_proposals.json').write_text(json.dumps(source_proposals))
    report = dict(prepared=True, classes=CLASSES, input_size=224, model_checkpoint_sha256=sha(checkpoint),
        compile_job_sha256=sha(args.compile_job / 'job.json'), cache_manifest_sha256=sha(args.cache / 'manifest.json'),
        annotations_sha256=sha(args.output / 'instances_val.json'), float_predictions_sha256=sha(prediction),
        source_proposals_sha256=sha(args.output / 'source_proposals.json'), nv12_sha256=checksum.hexdigest(),
        nv12_bytes=(args.output / 'inputs.nv12').stat().st_size, images=len(records), rows=rows,
        full_cuda_controls=controls, all_nv12_crops_match_float=True, source_sha256=sha(__file__),
        scope='Exact fixed-val11111NV12 ROIs and folded classifier float references. Source mainFCOS/center proposals remain floating; evaluates classifier quantization only, not a complete BPU pipeline or capture/map/vehicle result.')
    (args.output / 'evaluation.json').write_text(json.dumps(report, indent=2))
    (args.output / 'source.py').write_bytes(Path(__file__).read_bytes())
    print(json.dumps({key: report[key] for key in ['images', 'nv12_bytes', 'nv12_sha256', 'full_cuda_controls']}), flush=True)


if __name__ == '__main__':
    main()
