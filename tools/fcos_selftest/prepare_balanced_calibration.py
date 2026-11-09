#!/usr/bin/env python3
"""Replace calibration inputs with balanced reviewed training/outdoor frames."""
import argparse
import collections
import copy
import hashlib
import json
from pathlib import Path
import random

import cv2
import numpy as np

from train_native import Samples, nv12_tensor


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--source-job', type=Path, required=True)
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--vehicle-manifest', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    config_path = args.source_job / 'compile.yaml'
    config = copy.deepcopy(json.loads(config_path.read_text()))
    if config['input_parameters']['input_name'] != 'images_normalized_yuv444':
        raise ValueError('This comparison expects the verified normalized graph')
    source_graph = Path(config['model_parameters']['onnx_model'])
    proof = args.source_job / 'export/verification.json'
    if not json.loads(proof.read_text())['passed'] or json.loads(proof.read_text())['output_sha256'] != sha(source_graph):
        raise ValueError('Verified graph identity differs')
    data = Samples(args.data, 'train')
    rng = random.Random(20261108)
    selected = set()
    presence = [set(int(b[4]) for b in data.boxes[row['id']]) for row in data.rows]
    # Ensure every class and the reviewed white-paper source are represented.
    for category in range(6):
        candidates = [i for i, labels in enumerate(presence) if category in labels]
        rng.shuffle(candidates)
        if len(candidates) < 12:
            raise ValueError('Insufficient training positives for a class')
        selected.update(candidates[:12])
    white_paper = [i for i, row in enumerate(data.rows) if row['source'] == 'swim3']
    rng.shuffle(white_paper)
    selected.update(white_paper[:16])
    rest = [i for i, labels in enumerate(presence) if labels and i not in selected]
    rng.shuffle(rest)
    selected.update(rest[:max(0, 96 - len(selected))])
    if len(selected) != 96:
        raise ValueError('Expected 96 positive training frames')
    negatives = [i for i, labels in enumerate(presence) if not labels and data.rows[i]['source'] == 'salsa']
    rng.shuffle(negatives)
    if len(negatives) < 16:
        raise ValueError('Expected reviewed negative training frames')
    selected.update(negatives[:16])
    rows = [dict(path=str((args.data / data.rows[i]['file_name']).resolve()),
        source='public_train_' + data.rows[i]['source'], training_image_id=data.rows[i]['id'],
        positive_classes=sorted(presence[i]), source_sha256=sha(args.data / data.rows[i]['file_name']))
        for i in sorted(selected)]
    original = json.loads(args.vehicle_manifest.read_text())
    if original['public_split'] != 'train' or original['reserved_vehicle_sessions'] != ['indoor_spot']:
        raise ValueError('Unexpected vehicle calibration provenance')
    vehicle = [row for row in original['calibration'] if row['source'].startswith('vehicle_')]
    if len(vehicle) != 16 or any(row['source'] not in ['vehicle_outdoor_leaf', 'vehicle_outdoor_water'] for row in vehicle):
        raise ValueError('Expected the original sixteen outdoor calibration frames')
    rows.extend({key: row[key] for key in ['path', 'source', 'camera', 'source_sha256']} for row in vehicle)
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    calibration = out / 'calibration_npy'
    calibration.mkdir()
    cv2.setNumThreads(1)
    for index, row in enumerate(rows):
        path = Path(row['path'])
        if sha(path) != row['source_sha256']:
            raise ValueError('Source pixels changed')
        image = cv2.imread(str(path))
        if image is None:
            raise ValueError('Unreadable source image')
        height, width = image.shape[:2]
        scale = min(896 / width, 896 / height)
        rw, rh = round(width * scale), round(height * scale)
        padded = np.zeros((896, 896, 3), np.uint8)
        padded[:rh, :rw] = cv2.resize(image, (rw, rh), interpolation=cv2.INTER_LINEAR)
        tensor = nv12_tensor(padded).numpy()[None]
        if tensor.shape != (1, 3, 896, 896) or not np.isfinite(tensor).all():
            raise ValueError('Invalid normalized calibration input')
        destination = calibration / ('%03d.npy' % index)
        np.save(destination, tensor)
        row.update(file=str(destination), sha256=sha(destination))
    config['model_parameters']['working_dir'] = str(out / 'build')
    config['compiler_parameters']['input_source'] = {'images_normalized_yuv444': 'pyramid'}
    config['calibration_parameters']['cal_data_dir'] = str(calibration)
    (out / 'compile.yaml').write_text(json.dumps(config, indent=2))
    report = dict(calibration=rows, calibration_images=len(rows), source_job=str(args.source_job.resolve()),
        source_config_sha256=sha(config_path), onnx_sha256=sha(source_graph), verification_sha256=sha(proof),
        data_manifest_sha256=sha(args.data / 'manifest.json'),
        vehicle_manifest_sha256=sha(args.vehicle_manifest), source_counts=dict(collections.Counter(row['source'] for row in rows)),
        positive_image_counts_by_class=dict(collections.Counter(c for row in rows for c in row.get('positive_classes', []))),
        input_contract='normalized_yuv444; compiler mean=128,scale=1/128 applied to raw NV12 at runtime',
        public_split='train', reserved_vehicle_sessions=['indoor_spot'],
        scope='128-input calibration-data-only ablation; identical normalized float graph, weights, max/per-channel/O0. No evaluation images used. Outdoor calibration frames are not independent vehicle test data.',
        script_sha256=sha(__file__))
    (out / 'calibration_recipe.json').write_text(json.dumps(report, indent=2))
    print(json.dumps({key: report[key] for key in ['calibration_images', 'source_counts', 'positive_image_counts_by_class']}))


if __name__ == '__main__':
    main()
