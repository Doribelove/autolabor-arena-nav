#!/usr/bin/env python3
"""Export a fitted ROI model and balanced train-only normalized PTQ inputs."""
import argparse
import collections
import hashlib
import json
import os
from pathlib import Path

import cv2
import numpy as np
import onnx
import onnxruntime as ort
import torch

from native_refiner import build_refiner, crop_tensor


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--manifest', type=Path, required=True)
    parser.add_argument('--checkpoint', type=Path, required=True)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    torch.set_num_threads(4)
    cv2.setNumThreads(1)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    manifest = json.loads(args.manifest.read_bytes())
    if not manifest['training_eligible']:
        raise ValueError('Expected finalized train-only objects')
    saved = torch.load(str(args.checkpoint), map_location='cpu')
    if not saved.get('trained') or saved['classes'] != ['cigarette', 'paper', 'other'] or saved['training_manifest_sha256'] != sha(args.manifest):
        raise ValueError('Fitted task model/training data identity differs')
    data = Path(manifest['data'])
    if sha(data / 'manifest.json') != manifest['data_manifest_sha256']:
        raise ValueError('Canonical data identity changed')
    selected, parents, groups = [], collections.Counter(), collections.Counter()
    for target in range(3):
        ordered = sorted((row for row in manifest['records'] if row['target'] == target), key=lambda row:
            hashlib.sha256(json.dumps([row['sha256'], row['bbox_xyxy']], sort_keys=True).encode()).hexdigest())
        count = 0
        for row in ordered:
            if count >= 16:
                break
            if parents[row['file_name']] >= 2 or groups[row['group']] >= 4:
                continue
            selected.append(row)
            parents[row['file_name']] += 1
            groups[row['group']] += 1
            count += 1
        if count != 16:
            raise ValueError('Not enough balanced train-only calibration objects')
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    exported = output / 'export'
    exported.mkdir()
    calibration = output / 'calibration_npy'
    calibration.mkdir()
    inputs, records = [], []
    for index, row in enumerate(selected):
        path = data / row['file_name']
        if sha(path) != row['sha256']:
            raise ValueError('Training calibration image changed')
        image = cv2.imread(str(path))
        if image is None or image.shape[:2] != (row['height'], row['width']):
            raise ValueError('Calibration image dimensions differ')
        array = crop_tensor(image, row['bbox_xyxy'], context=1.4).numpy()[None]
        if array.shape != (1, 3, 224, 224) or not np.isfinite(array).all():
            raise ValueError('Invalid actual ROI tensor')
        file = calibration / ('%03d.npy' % index)
        np.save(file, array)
        records.append(dict(row, file=str(file), tensor_sha256=sha(file)))
        inputs.append(array)
    model = build_refiner(args.source).cuda().eval()
    model.load_state_dict(saved['state_dict'], strict=True)
    destination = exported / 'refiner.onnx'
    torch.onnx.export(model, torch.from_numpy(inputs[0]).cuda(), str(destination),
        input_names=['images_normalized_yuv444'], output_names=['class_logits'],
        opset_version=13, do_constant_folding=True)
    graph = onnx.load(str(destination))
    onnx.helper.set_model_props(graph, {'conbine.input_contract': 'normalized_yuv444',
        'conbine.classes': 'cigarette,paper,other', 'conbine.checkpoint_sha256': sha(args.checkpoint)})
    onnx.checker.check_model(graph)
    onnx.save(graph, str(destination))
    options = ort.SessionOptions()
    options.intra_op_num_threads = 4
    options.inter_op_num_threads = 1
    session = ort.InferenceSession(str(destination), options, providers=['CPUExecutionProvider'])
    checks = []
    with torch.no_grad():
        for index in [0, 16, 32]:
            expected = model(torch.from_numpy(inputs[index]).cuda()).cpu().numpy()
            actual = session.run(None, {'images_normalized_yuv444': inputs[index]})[0]
            error = float(np.max(np.abs(expected - actual)))
            if not np.isfinite(actual).all() or not np.allclose(actual, expected, atol=5e-4, rtol=1e-4):
                raise ValueError('Fitted ONNX differs from actual CUDA logits')
            checks.append(dict(target=selected[index]['target'], maximum_absolute_logit_difference=error))
    os.link(args.checkpoint, exported / 'checkpoint.pt')
    proof = dict(passed=True, output_sha256=sha(destination), checkpoint_sha256=sha(args.checkpoint),
        cuda_onnx_checks=checks, input_contract='(raw expanded YUV444 -128)/128 float32 NCHW; compiler performs runtime normalization.',
        scope='Torch constant-folded ONNX/actual CUDA equivalence on three train ROIs. No HMCT quantized or BPU accuracy established.')
    (exported / 'verification.json').write_text(json.dumps(proof, indent=2))
    config = dict(model_parameters=dict(onnx_model=str(destination), march='nash-m',
        working_dir=str(output / 'build'), output_model_file_prefix='fcos_roi_refiner'),
        input_parameters=dict(input_name='images_normalized_yuv444', input_shape='1x3x224x224',
            input_type_rt='nv12', input_type_train='yuv444', input_layout_train='NCHW',
            mean_value='128.0', scale_value='0.0078125'),
        calibration_parameters=dict(cal_data_dir=str(calibration), calibration_type='max', per_channel=True),
        compiler_parameters=dict(compile_mode='latency', core_num=1, optimize_level='O1',
            input_source={'images_normalized_yuv444': 'pyramid'}, jobs=1))
    (output / 'compile.yaml').write_text(json.dumps(config, indent=2))
    report = dict(compiled=False, classes=manifest['classes'], checkpoint_sha256=sha(args.checkpoint),
        manifest_sha256=sha(args.manifest), onnx_sha256=sha(destination), verification=proof,
        calibration=records, calibration_scope='48train-only object ROIs,16per class, max2per parent/max4per source group. No vehicle or held-out image calibration.',
        source_sha256={str(path): sha(path) for path in [Path(__file__), Path(__file__).with_name('native_refiner.py')]},
        environment=dict(torch=torch.__version__, opencv=cv2.__version__, numpy=np.__version__),
        scope='Private proposed second-stage model. Compiler must report real BPU/CPU placement and board comparisons before cascade deployment.')
    (output / 'job.json').write_text(json.dumps(report, indent=2))
    (output / 'preparation_source.py').write_bytes(Path(__file__).read_bytes())
    print(json.dumps(dict(output=str(output), calibration_objects=len(records), onnx_sha256=sha(destination), checks=checks)))


if __name__ == '__main__':
    main()
