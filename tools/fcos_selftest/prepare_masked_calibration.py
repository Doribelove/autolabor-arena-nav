#!/usr/bin/env python3
"""Compare the original 32-input calibration with production pixel masks.

Only already selected outdoor rear views change. No new pictures, labels,
split changes or production configuration edits are made.
"""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import sys

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'distribution/j6m_bpu_navigation'))
from surround.detection_views import DetectionMasks


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def normalized_input(image):
    height, width = image.shape[:2]
    scale = min(896 / width, 896 / height)
    rw, rh = round(width * scale), round(height * scale)
    padded = np.zeros((896, 896, 3), np.uint8)
    padded[:rh, :rw] = cv2.resize(image, (rw, rh), interpolation=cv2.INTER_LINEAR)
    planar = cv2.cvtColor(padded, cv2.COLOR_BGR2YUV_I420).reshape(-1)
    area = 896 * 896
    y = planar[:area].reshape(896, 896)
    u = planar[area:area * 5 // 4].reshape(448, 448).repeat(2, 0).repeat(2, 1)
    v = planar[area * 5 // 4:].reshape(448, 448).repeat(2, 0).repeat(2, 1)
    return ((np.stack([y, u, v]).astype(np.float32) - 128.) / 128.)[None]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--source-job', type=Path, required=True)
    parser.add_argument('--masks', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    config_path = args.source_job / 'compile.yaml'
    config = copy.deepcopy(json.loads(config_path.read_text()))
    manifest_path = args.source_job / 'job.json'
    source = json.loads(manifest_path.read_text())
    if (source['export']['input_contract'] != 'normalized_yuv444'
            or len(source['calibration']) != 32
            or source['export']['checkpoint_sha256'] != sha(args.source_job / 'export/checkpoint.pt')):
        raise ValueError('Expected the original verified 32-input normalized calibration')
    masks = DetectionMasks(args.masks)
    if set(masks.masks) != {'rear'}:
        raise ValueError('This controlled experiment only changes the rear mask')
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    calibration = output / 'calibration_npy'
    calibration.mkdir()
    cv2.setNumThreads(1)
    rows = []
    for index, original in enumerate(source['calibration']):
        row = dict(original)
        path, old_file = Path(row['path']), Path(row['file'])
        if sha(path) != row['source_sha256'] or sha(old_file) != row['sha256']:
            raise ValueError('Calibration provenance changed')
        image = cv2.imread(str(path))
        if image is None:
            raise ValueError('Unreadable calibration image')
        rebuilt = normalized_input(image)
        if not np.array_equal(rebuilt, np.load(old_file)):
            raise ValueError('Unmasked reconstruction differs from original tensor')
        camera = row.get('camera')
        changed_pixels = 0
        if camera in masks.masks:
            if row['source'] not in {'vehicle_outdoor_leaf', 'vehicle_outdoor_water'}:
                raise ValueError('Unexpected masked calibration source')
            masked = masks.apply({camera: image})[camera]
            changed_pixels = int(np.count_nonzero(np.any(image != masked, axis=2)))
            rebuilt = normalized_input(masked)
        destination = calibration / ('%03d.npy' % index)
        np.save(destination, rebuilt)
        row.update(file=str(destination), sha256=sha(destination),
                   unmasked_file=str(old_file), unmasked_sha256=original['sha256'],
                   unmasked_reconstruction_exact=True, changed_bgr_pixels=changed_pixels,
                   tensor_changed=not np.array_equal(rebuilt, np.load(old_file)))
        rows.append(row)
    changed = [row for row in rows if row['tensor_changed']]
    if len(changed) != 4 or any(row.get('camera') != 'rear' for row in changed):
        raise ValueError('Expected exactly four outdoor rear calibration changes')
    config['model_parameters']['working_dir'] = str(output / 'build')
    config['compiler_parameters']['input_source'] = {'images_normalized_yuv444': 'pyramid'}
    config['calibration_parameters']['cal_data_dir'] = str(calibration)
    (output / 'compile.yaml').write_text(json.dumps(config, indent=2))
    report = dict(calibration=rows, calibration_images=len(rows), changed_inputs=len(changed),
        source_job=str(args.source_job.resolve()), source_manifest_sha256=sha(manifest_path),
        source_config_sha256=sha(config_path), model_sha256=sha(config['model_parameters']['onnx_model']),
        masks=str(args.masks.resolve()), masks_sha256=masks.sha256,
        public_split='train', reserved_vehicle_sessions=['indoor_spot'],
        scope='Identical graph/weights/32-input order/max/per-channel/O0; only the four outdoor rear inputs use the unchanged production pixel mask. All original input tensors reconstructed exactly first. No labels or independent evaluation images used.',
        script_sha256=sha(__file__))
    (output / 'calibration_recipe.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(dict(output=str(output), calibration_images=len(rows), changed_inputs=len(changed), masks_sha256=masks.sha256)), flush=True)


if __name__ == '__main__':
    main()
