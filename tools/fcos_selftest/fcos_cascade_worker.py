#!/usr/bin/env python3
"""Two resident actual BPU models over streamed saved encoded images only."""
import argparse
import copy
import gzip
import hashlib
import json
from pathlib import Path
import sys
import time

import cv2
import numpy as np

from native_tensor import TensorEngine
from fcos_tensor import ResidentFcosTensor
from fcos_decode import decode
from fcos_cascade_ops import prepare_main, prepare_roi, map_detections
from six_cascade_ops import candidates as six_candidates, reclassify, unique_objects


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--root', type=Path, required=True)
    args = parser.parse_args()
    job = json.loads((args.root / 'job.json').read_bytes())
    main_deployment, roi_deployment = job['main_deployment'], job['refiner_deployment']
    roi_classes = job.get('refiner_classes', 3)
    if roi_classes not in [3, 6]:
        raise ValueError('Expected a verified three-way or six-way refiner')
    cv2.setNumThreads(1)
    with ResidentFcosTensor(main_deployment['library'], main_deployment['model'], main_deployment['model_name'],
            main_deployment['model_sha256'], 6) as detector, TensorEngine(roi_deployment['library'],
            roi_deployment['model'], roi_deployment['model_name'], roi_deployment['model_sha256']) as refiner:
        size, roi_size = detector.binding.input_size, 224
        if size != main_deployment.get('input_size', 896) or list(detector.binding.strides) != main_deployment['strides']:
            raise ValueError('Main actual geometry differs from profile')
        metadata = refiner.metadata
        ys = [index for index, spec in enumerate(metadata['inputs']) if spec['shape'] == [1, roi_size, roi_size, 1] and spec['type'] == 3]
        if len(metadata['inputs']) != 2 or len(ys) != 1 or len(metadata['outputs']) != 1 or metadata['outputs'][0]['shape'] != [1, roi_classes]:
            raise ValueError('Refiner actual tensor interface changed')
        y_index, uv_index = ys[0], 1 - ys[0]
        if metadata['inputs'][uv_index]['shape'] != [1, 112, 112, 2] or metadata['inputs'][uv_index]['type'] != 3:
            raise ValueError('Unexpected actual refiner UV plane')
        def classify(payload):
            raw = np.frombuffer(payload, np.uint8)
            inputs = [None, None]
            inputs[y_index] = raw[:roi_size * roi_size].reshape(1, roi_size, roi_size, 1)
            inputs[uv_index] = raw[roi_size * roi_size:].reshape(1, 112, 112, 2)
            tensors, timing = refiner.infer(inputs)
            logits = tensors[0].reshape(roi_classes)
            if not np.isfinite(logits).all():
                raise ValueError('Nonfinite actual classifier logits')
            probability = np.exp(logits - logits.max())
            probability /= probability.sum()
            return probability, logits, timing
        # Model warmups use a saved frame; no model counters are inferred.
        frames = []
        for index, row in enumerate(job['images']):
            stream_started = time.monotonic()
            encoded = sys.stdin.buffer.read(row['encoded_bytes'])
            if hashlib.sha256(encoded).hexdigest() != row['image_sha256']:
                raise ValueError('Saved encoded image changed')
            started = time.monotonic()
            image = cv2.imdecode(np.frombuffer(encoded, np.uint8), cv2.IMREAD_COLOR)
            if image is None or image.shape[:2] != (row['height'], row['width']):
                raise ValueError('Actual source geometry changed')
            decoded_at = time.monotonic()
            main_payload, geometry = prepare_main(image, size)
            prepared_at = time.monotonic()
            warmup_s = 0.
            if index == 0:
                warmup_started = time.monotonic()
                sample_roi = prepare_roi(image, [0, 0, image.shape[1], image.shape[0]])
                for _ in range(5):
                    detector.infer(main_payload)
                    classify(sample_roi)
                warmup_s = time.monotonic() - warmup_started
            model_started = time.monotonic()
            raw, main_timing = detector.infer(main_payload)
            main_done = time.monotonic()
            original = map_detections(decode(raw, min_confidence=.05, strides=detector.binding.strides, input_size=size), geometry)
            main_decoded = time.monotonic()
            candidates = sorted((i for i, value in enumerate(original) if value['class_id'] in [0, 1] and
                value['confidence'] >= job['minimum_original_confidence']), key=lambda i: (-original[i]['confidence'], i))
            if job['maximum_rois']:
                candidates = candidates[:job['maximum_rois']]
            if roi_classes == 6:
                candidates = six_candidates(original, job['minimum_original_confidence'], job['maximum_rois'])
            if job.get('main_only'):
                candidates = []
            selected, roi_rows = set(candidates), []
            refined = []
            roi_cpu_ms = 0.
            for proposal_index, detection in enumerate(original):
                if roi_classes == 3 and detection['class_id'] not in [0, 1]:
                    refined.append(copy.deepcopy(detection))
                    continue
                if job.get('main_only'):
                    refined.append(copy.deepcopy(detection))
                    continue
                if proposal_index not in selected:
                    continue
                before = time.monotonic()
                roi_payload = prepare_roi(image, detection['bbox_original'])
                roi_cpu_ms += (time.monotonic() - before) * 1000
                probability, logits, timing = classify(roi_payload)
                result = copy.deepcopy(detection)
                if roi_classes == 6:
                    result = reclassify(detection, probability)
                else:
                    result['confidence'] *= float(probability[detection['class_id']])
                refined.append(result)
                roi_rows.append(dict(proposal_index=proposal_index, class_id=detection['class_id'],
                    source_bbox=detection['bbox_original'], original_confidence=detection['confidence'],
                    input_sha256=hashlib.sha256(roi_payload).hexdigest(), probabilities=probability.tolist(),
                    logits=logits.tolist(), timing=timing))
            ended = time.monotonic()
            if roi_classes == 6 and not job.get('main_only'):
                refined = unique_objects(refined)
                ended = time.monotonic()
            if roi_classes == 3 and ([value for value in original if value['class_id'] not in [0, 1]] !=
                [value for value in refined if value['class_id'] not in [0, 1]]):
                raise ValueError('Other four detection classes changed')
            frames.append(dict(file_name=row['file_name'], source_image_sha256=row['image_sha256'],
                main_nv12_sha256=hashlib.sha256(main_payload).hexdigest(), original=original, refined=refined,
                rois=roi_rows, main_timing=main_timing, timing=dict(
                    image_decode_ms=(decoded_at - started) * 1000,
                    main_preprocess_ms=(prepared_at - decoded_at) * 1000,
                    main_infer_ms=(main_done - model_started) * 1000, main_decode_ms=(main_decoded - main_done) * 1000,
                    roi_preprocess_ms=roi_cpu_ms, total_saved_frame_ms=(ended - started - warmup_s) * 1000,
                    total_streamed_frame_ms=(ended - stream_started - warmup_s) * 1000,
                    sum_actual_bpu_vendor_ms=main_timing['vendor_infer_ms'] + sum(value['timing']['vendor_infer_ms'] for value in roi_rows))))
            if index % 20 == 0:
                print(json.dumps(dict(image=index, rois=len(roi_rows))), flush=True)
        if sys.stdin.buffer.read(1):
            raise ValueError('Trailing encoded inputs')
        report = dict(main_model_sha256=main_deployment['model_sha256'], refiner_model_sha256=roi_deployment['model_sha256'],
            main_actual_metadata=detector.metadata, refiner_actual_metadata=refiner.metadata,
            frames=frames, input_size=size, maximum_rois=job['maximum_rois'], minimum_original_confidence=job['minimum_original_confidence'],
            main_only=bool(job.get('main_only')),
            refiner_classes=roi_classes,
            cpu_environment=dict(opencv=cv2.__version__, numpy=np.__version__, python=sys.version),
            scope='Both learned networks executed by actual J6M tensor engines. Saved encoded-image CPU decode/NV12/crops and output decoding included in frame timing. Excludes capture/TF/map/ROS/vehicle control. First-frame model warmup excluded.')
        if job.get('result_encoding') == 'gzip':
            with gzip.open(str(args.root / 'cascade_results.json.gz'), 'wt', encoding='utf8') as stream:
                json.dump(report, stream, separators=(',', ':'))
        else:
            (args.root / 'cascade_results.json').write_text(json.dumps(report))


if __name__ == '__main__':
    main()
