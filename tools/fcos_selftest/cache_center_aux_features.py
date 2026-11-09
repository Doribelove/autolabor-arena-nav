#!/usr/bin/env python3
"""Cache real frozen-FCOS features for lightweight small-target head training."""
import argparse
import fcntl
import hashlib
import json
from pathlib import Path
import time

import cv2
import numpy as np
import torch

from native_float import build_model, checkpoint_with_metadata
from native_center_aux import make_targets
from train_native import ROOT
from train_resolution import ResolutionSamples
from surround.fcos_decode import decode


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


@torch.no_grad()
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--checkpoint', type=Path, required=True)
    parser.add_argument('--probe', type=Path, required=True)
    parser.add_argument('--reference', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--resume', action='store_true')
    parser.add_argument('--size', type=int, choices=[640, 1280], default=1280)
    parser.add_argument('--train-only', action='store_true', help='Additional actual image-scale training features, no validation claim')
    args = parser.parse_args()
    if args.size != 1280 and not args.train_only:
        raise ValueError('The fixed validation comparison is1280; other scales are training augmentation only')
    torch.set_num_threads(4)
    cv2.setNumThreads(1)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    data = args.data.resolve()
    manifest = json.loads((data / 'manifest.json').read_bytes())
    if not manifest['training_eligible']:
        raise ValueError('Finalized train-only data required')
    for name, digest in manifest['preserved_split_sha256'].items():
        if sha(data / name) != digest:
            raise ValueError('Protected evaluation identity changed')
    probe = json.loads((args.probe / 'probe.json').read_bytes())
    if not probe['passed'] or probe['base_checkpoint']['sha256'] != sha(args.checkpoint):
        raise ValueError('Actual auxiliary gradient/export probe required for this base')
    for name, digest in probe['source_sha256'].items():
        if sha(name) != digest:
            raise ValueError('Probed source changed: ' + name)
    reference = json.loads((args.reference / 'comparison.json').read_bytes())
    reference_predictions = json.loads((args.reference / 'predictions.json').read_bytes())['full']
    if reference['annotations_sha256'] != sha(data / 'instances_val.json') or reference['checkpoint']['sha256'] != sha(args.checkpoint):
        raise ValueError('Expected fixed1280 validation reference with same base')
    reference_trace = {row['file_name']: row for row in reference['trace']}
    sources = [Path(__file__), Path(__file__).with_name('native_float.py'), Path(__file__).with_name('native_center_aux.py'),
        Path(__file__).with_name('train_resolution.py'), Path(__file__).with_name('train_native.py'),
        ROOT / 'distribution/j6m_bpu_navigation/surround/fcos_decode.py']
    contract = dict(data=str(data), data_manifest_sha256=sha(data / 'manifest.json'),
        checkpoint_sha256=sha(args.checkpoint), probe_sha256=sha(args.probe / 'probe.json'),
        validation_reference_sha256=sha(args.reference / 'comparison.json'),
        protected_split_sha256=manifest['preserved_split_sha256'], input_size=args.size,
        train_only=args.train_only,
        training_feature_dtype='float16', validation_feature_dtype='float32',
        source_sha256={str(path.resolve()): sha(path) for path in sources})
    output = args.output.resolve()
    if args.resume:
        if json.loads((output / 'contract.json').read_bytes()) != contract:
            raise ValueError('Cannot resume a cache from changed input/model/source')
    else:
        output.mkdir(parents=True, exist_ok=False)
        (output / 'contract.json').write_text(json.dumps(contract, indent=2))
        for path in sources:
            destination = output / 'source' / path.resolve().relative_to(ROOT)
            destination.parent.mkdir(parents=True, exist_ok=True)
            destination.write_bytes(path.read_bytes())
    lock = (output / 'writer.lock').open('a')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    existing = []
    index_path = output / 'index.jsonl'
    if args.resume and index_path.exists():
        existing = [json.loads(line) for line in index_path.read_text().splitlines()]
    state, metadata = checkpoint_with_metadata(args.checkpoint)
    model = build_model(ROOT / 'runtime/fcos_selftest_20261107/Heal-main').cuda().eval()
    model.load_state_dict(state, strict=True)
    entries, cursor, started = [], 0, time.monotonic()
    log = index_path.open('a')
    for split in (['train'] if args.train_only else ['train', 'val']):
        samples = ResolutionSamples(data, split, args.size)
        directory = output / split
        directory.mkdir(exist_ok=args.resume)
        for index, row in enumerate(samples.rows):
            source = data / row['file_name']
            digest = sha(source)
            if cursor < len(existing):
                previous = existing[cursor]
                if (previous['split'] != split or previous['index'] != index or previous['image_sha256'] != digest
                        or previous['file_name'] != row['file_name'] or sha(output / previous['feature_file']) != previous['feature_sha256']):
                    raise ValueError('Previously completed cache prefix changed')
                entries.append(previous)
                cursor += 1
                continue
            item = samples[index]
            inputs = item['img'][None].cuda()
            features = model.backbone(inputs)
            pyramid = model.neck(features)
            low, high = features[1][0], pyramid[0][0]
            if (low.shape != (32, args.size // 4, args.size // 4)
                    or high.shape != (120, args.size // 8, args.size // 8)
                    or not torch.isfinite(low).all() or not torch.isfinite(high).all()):
                raise ValueError('Invalid actual frozen feature input')
            dtype = torch.float16 if split == 'train' else torch.float32
            stored_low, stored_high = low.to(dtype), high.to(dtype)
            quantization_error = [float((stored_low.float() - low).abs().max()), float((stored_high.float() - high).abs().max())]
            path = directory / ('%06d.npz' % index)
            np.savez(path, low=stored_low.cpu().numpy(), high=stored_high.cpu().numpy())
            boxes, classes = item['boxes'].numpy(), item['labels'].numpy()
            targets = make_targets(boxes, classes, item['supervised'].numpy(), args.size, valid_size=item['size'])
            entry = dict(split=split, index=index, image_id=row['id'], file_name=row['file_name'],
                source=row['source'], group=row['group'], image_sha256=digest, input_size=args.size,
                input_tensor_sha256=hashlib.sha256(item['img'].numpy().tobytes()).hexdigest(),
                feature_file=str(path.relative_to(output)), feature_sha256=sha(path),
                feature_bytes=path.stat().st_size, feature_dtype=str(stored_low.cpu().numpy().dtype),
                storage_max_abs=quantization_error, original_size=[row['width'], row['height']],
                valid_size=item['size'], scale=item['scale'], boxes_model=boxes.tolist(), classes=classes.tolist(),
                supervised=item['supervised'].numpy().tolist(), small_positive_counts=targets['regression'].sum((1, 2)).tolist(),
                subgrid_positive_centers=targets['tiny_centers'], target_collisions=targets['collisions'])
            if split == 'val':
                control = reference_trace[row['file_name']]
                if digest != control['image_sha256'] or entry['input_tensor_sha256'] != control['tensor_sha256']:
                    raise ValueError('Validation pixels/input tensor differ from prior actual reference')
                raw = [value[0].float().cpu().numpy() for group in model.head(pyramid) for value in group]
                predictions = decode(raw, min_confidence=.05, input_size=args.size)
                sx, sy = item['scale']
                rw, rh = item['size']
                for prediction in predictions:
                    box = np.asarray(prediction['bbox_model_px'])
                    box[[0, 2]] = np.clip(box[[0, 2]], 0, rw) / sx
                    box[[1, 3]] = np.clip(box[[1, 3]], 0, rh) / sy
                    prediction['bbox_original'] = box.tolist()
                if predictions != reference_predictions[index]:
                    raise ValueError('Actual original FCOS detections changed at fixed validation image%d' % index)
                entry['original_predictions'] = predictions
                entry['reference_input_and_original_detections_exact'] = True
            entries.append(entry)
            log.write(json.dumps(entry) + '\n')
            log.flush()
            cursor += 1
            if index % 25 == 0:
                progress = dict(split=split, image=index, completed_entries=cursor, elapsed_s=time.monotonic() - started,
                    feature_bytes=sum(value['feature_bytes'] for value in entries))
                (output / 'progress.json').write_text(json.dumps(progress, indent=2))
                print(json.dumps(progress), flush=True)
    for name, digest in contract['source_sha256'].items():
        if sha(name) != digest:
            raise ValueError('Source changed while extracting cache')
    log.close()
    report = dict(status='complete', contract_sha256=sha(output / 'contract.json'), index_sha256=sha(index_path),
        checkpoint=metadata, entries=len(entries), train_images=sum(row['split'] == 'train' for row in entries),
        validation_images=sum(row['split'] == 'val' for row in entries), feature_bytes=sum(row['feature_bytes'] for row in entries),
        maximum_train_storage_error=np.max([row['storage_max_abs'] for row in entries if row['split'] == 'train'], axis=0).tolist(),
        small_training_targets=np.asarray([row['small_positive_counts'] for row in entries if row['split'] == 'train']).sum(0).tolist(),
        validation_inputs_and_original_detections_exact=None if args.train_only else all(row['reference_input_and_original_detections_exact'] for row in entries if row['split'] == 'val'),
        input_size=args.size, train_only=args.train_only,
        elapsed_s=time.monotonic() - started,
        scope=('Actual additional image-scale training augmentation only, no validation inference or accuracy claim. ' if args.train_only else
            'Train FP16 storage, validation full FP32; all166 original FCOS detections and inputs checked against fixed1280 reference. ')
            + 'Real frozen CUDA backbone/FPN features; final tests not loaded/scored, no production or hardware motion.')
    (output / 'manifest.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report), flush=True)


if __name__ == '__main__':
    main()
