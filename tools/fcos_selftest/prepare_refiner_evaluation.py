#!/usr/bin/env python3
"""Reconstruct exact NV12 ROIs for a saved CUDA validation reference."""
import argparse
import hashlib
import json
import os
from pathlib import Path

import cv2
import numpy as np

from native_refiner import crop_tensor


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--manifest', type=Path, required=True)
    parser.add_argument('--reference', type=Path, required=True)
    parser.add_argument('--compile-job', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    manifest = json.loads(args.manifest.read_bytes())
    reference = json.loads((args.reference / 'comparison.json').read_bytes())
    job = json.loads((args.compile_job / 'job.json').read_bytes())
    if job['checkpoint_sha256'] != reference['checkpoint_sha256'] or job['manifest_sha256'] != sha(args.manifest):
        raise ValueError('PTQ/floating reference source weights or labels differ')
    if reference['training_manifest_sha256'] != sha(args.manifest):
        raise ValueError('Floating classifier training data differs')
    helper = Path(__file__).with_name('native_refiner.py')
    recorded = [digest for name, digest in reference['source_sha256'].items() if Path(name).name == helper.name]
    if recorded != [sha(helper)]:
        raise ValueError('ROI pixel preprocessing implementation changed')
    if reference['environment']['opencv'] != cv2.__version__ or reference['environment']['numpy'] != np.__version__:
        raise ValueError('Floating reference preprocessing library versions differ')
    data = Path(manifest['data'])
    if sha(data / 'manifest.json') != manifest['data_manifest_sha256']:
        raise ValueError('Canonical data identity changed')
    validation = data / 'instances_val.json'
    if sha(validation) != reference['annotations_sha256']:
        raise ValueError('Fixed validation annotation identity changed')
    doc = json.loads(validation.read_bytes())
    predictions = json.loads((args.reference / 'predictions.json').read_bytes())
    images = {row['file_name']: row['sha256'] for row in reference['source_images']}
    if len(predictions) != len(doc['images']):
        raise ValueError('Incomplete actual floating predictions')
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    rows, digest = [], hashlib.sha256()
    cv2.setNumThreads(1)
    with (output / 'inputs.nv12').open('wb') as stream:
        for image_index, (row, detections) in enumerate(zip(doc['images'], predictions)):
            path = data / row['file_name']
            if sha(path) != images[row['file_name']]:
                raise ValueError('Floating source pixels changed')
            image = cv2.imread(str(path))
            if image is None or image.shape[:2] != (row['height'], row['width']):
                raise ValueError('Floating source geometry changed')
            for proposal_index, detection in enumerate(detections):
                if detection['class_id'] not in [0, 1]:
                    continue
                if 'refiner_probabilities' not in detection:
                    x, y, right, bottom = detection['bbox_original']
                    if detection['confidence'] != 0 or right > x and bottom > y:
                        raise ValueError('Missing floating ROI reference')
                    continue
                tensor = crop_tensor(image, detection['bbox_original'], context=1.4).numpy()
                raw = np.rint(tensor * 128 + 128)
                if not np.isfinite(raw).all() or raw.min() < 0 or raw.max() > 255:
                    raise ValueError('Invalid reconstructed YUV bytes')
                raw = raw.astype(np.uint8)
                if not all(np.array_equal(raw[c], raw[c, ::2, ::2].repeat(2, 0).repeat(2, 1)) for c in [1, 2]):
                    raise ValueError('Expected nearest expanded 4:2:0 chroma')
                payload = raw[0].tobytes() + np.stack([raw[1, ::2, ::2], raw[2, ::2, ::2]], axis=-1).tobytes()
                if len(payload) != 224 * 224 * 3 // 2:
                    raise ValueError('Unexpected NV12 payload size')
                stream.write(payload)
                digest.update(payload)
                rows.append(dict(image_index=image_index, proposal_index=proposal_index,
                    source_image_sha256=images[row['file_name']], nv12_sha256=hashlib.sha256(payload).hexdigest(),
                    class_id=detection['class_id'], bbox_original=detection['bbox_original'],
                    original_confidence=detection['original_confidence'],
                    float_probabilities=detection['refiner_probabilities']))
            if image_index % 25 == 0:
                print(json.dumps(dict(image=image_index, rois=len(rows))), flush=True)
    if len(rows) != reference['evaluated_proposals']:
        raise ValueError('Floating/byte-reconstruction ROI counts differ')
    os.link(args.reference / 'predictions.json', output / 'float_predictions.json')
    os.link(validation, output / 'instances_val.json')
    report = dict(prepared=True, model_checkpoint_sha256=job['checkpoint_sha256'],
        manifest_sha256=sha(args.manifest), annotations_sha256=sha(validation),
        float_reference=str(args.reference.resolve()), float_reference_report_sha256=sha(args.reference / 'comparison.json'),
        float_predictions_sha256=sha(args.reference / 'predictions.json'),
        nv12_sha256=digest.hexdigest(), nv12_bytes=(output / 'inputs.nv12').stat().st_size,
        images=len(doc['images']), rows=rows, input_size=224,
        preprocessing_versions=dict(opencv=cv2.__version__, numpy=np.__version__),
        source_sha256={str(path): sha(path) for path in [Path(__file__), helper]},
        scope='Exact saved validation ROIs and previously measured CUDA classifier probabilities. The detector proposals remain float FCOS v4; this isolates classifier quantization and is not a whole BPU cascade or vehicle accuracy test.')
    (output / 'evaluation.json').write_text(json.dumps(report, indent=2))
    (output / 'preparation_source.py').write_bytes(Path(__file__).read_bytes())
    print(json.dumps({key: report[key] for key in ['images', 'nv12_bytes', 'nv12_sha256']}), flush=True)


if __name__ == '__main__':
    main()
