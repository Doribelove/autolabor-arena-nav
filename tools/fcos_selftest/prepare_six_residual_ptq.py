#!/usr/bin/env python3
"""Fold the learned six-way correction and prepare train-only nash-m PTQ."""
import argparse
import collections
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np
import onnx
import onnxruntime as ort
import torch

from fit_six_class_refiner import SixObjects
from native_refiner import build_refiner, crop_tensor
from native_six_residual import SixResidualHead
from train_native import ROOT, CLASSES

WORK = ROOT / 'runtime/fcos_goal_20261108'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--checkpoint', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    torch.set_num_threads(4)
    cv2.setNumThreads(1)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    manifest = json.loads((args.data / 'manifest.json').read_bytes())
    saved = torch.load(str(args.checkpoint), map_location='cpu')
    anchor_path = WORK / 'clean_six_class_export/fitted_six_class.pt'
    anchor = torch.load(str(anchor_path), map_location='cpu')
    if (not manifest['training_eligible'] or (args.data / 'REVOCATION.json').exists()
            or saved['model_kind'] != 'six_residual_mlp' or not saved['trained']
            or saved['data_manifest_sha256'] != sha(args.data / 'manifest.json')
            or saved['anchor_checkpoint_sha256'] != sha(anchor_path)):
        raise ValueError('Actual identity-filtered six-way learned correction required')
    for name, digest in manifest['preserved_split_sha256'].items():
        if sha(args.data / name) != digest:
            raise ValueError('Protected evaluation annotation changed')
    head = SixResidualHead(anchor['state_dict']['classifier.weight'], anchor['state_dict']['classifier.bias'],
        torch.zeros(384), torch.ones(384), width=saved['width']).cuda().eval()
    head.load_state_dict(saved['state_dict'], strict=True)
    folded = head.fold_for_export().eval()
    cache = WORK / 'six_validation_cache'
    cache_manifest = json.loads((cache / 'manifest.json').read_bytes())
    if cache_manifest['status'] != 'complete' or cache_manifest['data_manifest_sha256'] != saved['data_manifest_sha256']:
        raise ValueError('Actual fixed-validation embedding identity differs')
    maximum, vectors = 0., 0
    with torch.no_grad():
        for line in (cache / 'index.jsonl').read_text().splitlines():
            row = json.loads(line)
            if sha(cache / row['features']) != row['feature_sha256']:
                raise ValueError('Actual source embedding changed')
            values = torch.from_numpy(np.load(cache / row['features'])['features']).cuda()
            for first in range(0, len(values), 64):
                original = head(values[first:first + 64])
                actual = folded(values[first:first + 64])
                torch.testing.assert_close(actual, original, atol=2e-4, rtol=1e-4)
                maximum = max(maximum, float((actual - original).abs().max()))
            vectors += len(values)
    objects = SixObjects(args.data)
    selected, parents, groups = [], collections.Counter(), collections.Counter()
    for category in range(6):
        choices = sorted((row for row in objects.rows if row['target'] == category),
            key=lambda row: hashlib.sha256(json.dumps([row['file_name'], row['box']], sort_keys=True).encode()).hexdigest())
        count = 0
        for row in choices:
            if count == 8:
                break
            if parents[row['file_name']] >= 2 or groups[(category, row['group'])] >= 4:
                continue
            selected.append(dict(row, image_path=str(args.data / row['file_name'])))
            parents[row['file_name']] += 1
            groups[(category, row['group'])] += 1
            count += 1
        if count != 8:
            raise ValueError('Need eight diverse train objects per class')
    proof = json.loads((WORK / 'six_objectness/comparison.json').read_bytes())
    if proof['data_manifest_sha256'] != saved['data_manifest_sha256']:
        raise ValueError('Known-nontarget source identity differs')
    train_names = {row['file_name'] for row in objects.rows}
    negative_count = 0
    for row in sorted(proof['negative_records'], key=lambda row: hashlib.sha256(json.dumps(row, sort_keys=True).encode()).hexdigest()):
        if negative_count == 16:
            break
        if row['file_name'] not in train_names or parents[row['file_name']] >= 2:
            continue
        if sha(args.data / row['file_name']) != row['sha256']:
            raise ValueError('Known-nontarget original pixels changed')
        selected.append(dict(file_name=row['file_name'], image_path=str(args.data / row['file_name']),
            box=row['bbox_xyxy'], target=-1, group=row['group'], source=row['source'],
            width=row['width'], height=row['height'], provenance=row['provenance']))
        parents[row['file_name']] += 1
        negative_count += 1
    if negative_count != 16:
        raise ValueError('Need sixteen verified train-only non-target regions')
    args.output.mkdir(parents=True, exist_ok=False)
    export = args.output / 'export'
    export.mkdir()
    calibration = args.output / 'calibration_npy'
    calibration.mkdir()
    inputs, records = [], []
    for i, row in enumerate(selected):
        image = cv2.imread(row['image_path'])
        if image is None or image.shape[:2] != (row['height'], row['width']):
            raise ValueError('Calibration native geometry differs')
        array = crop_tensor(image, row['box'], context=1.4).numpy()[None]
        if array.shape != (1, 3, 224, 224) or not np.isfinite(array).all():
            raise ValueError('Actual normalized training tensor invalid')
        path = calibration / ('%03d.npy' % i)
        np.save(path, array)
        inputs.append(array)
        records.append(dict(row, image_sha256=sha(row['image_path']), tensor_sha256=sha(path),
            calibration_file=str(path.resolve())))
    model = build_refiner(ROOT / 'runtime/fcos_selftest_20261107/Heal-main').cuda().eval()
    model.classifier = torch.nn.Conv2d(384, 6, 1).cuda()
    model.load_state_dict(anchor['state_dict'], strict=True)
    model.classifier = folded
    graph_path = export / 'six_residual.onnx'
    torch.onnx.export(model, torch.from_numpy(inputs[0]).cuda(), str(graph_path), opset_version=13,
        input_names=['images_normalized_yuv444'], output_names=['six_class_logits'], do_constant_folding=True)
    graph = onnx.load(str(graph_path))
    onnx.helper.set_model_props(graph, {'conbine.input_contract': 'normalized_yuv444',
        'conbine.classes': ','.join(CLASSES), 'conbine.checkpoint_sha256': sha(args.checkpoint)})
    onnx.checker.check_model(graph)
    onnx.save(graph, str(graph_path))
    options = ort.SessionOptions()
    options.intra_op_num_threads = 4
    options.inter_op_num_threads = 1
    session = ort.InferenceSession(str(graph_path), options, providers=['CPUExecutionProvider'])
    controls = []
    with torch.no_grad():
        for index in [0, 8, 16, 24, 32, 40, 48]:
            expected = model(torch.from_numpy(inputs[index]).cuda()).cpu().numpy()
            actual = session.run(None, {'images_normalized_yuv444': inputs[index]})[0]
            np.testing.assert_allclose(actual, expected, atol=5e-4, rtol=1e-4)
            controls.append(dict(target=selected[index]['target'], max_abs=float(np.max(np.abs(actual - expected)))))
    full_checkpoint = export / 'full_float_model.pt'
    torch.save(dict(state_dict={key: value.detach().cpu() for key, value in model.state_dict().items()},
        trained=True, classes=CLASSES, model_kind='six_residual_roi_classifier',
        width=saved['width'], normalization_folded=True, data_manifest_sha256=saved['data_manifest_sha256'],
        source_head_sha256=sha(args.checkpoint), anchor_checkpoint_sha256=sha(anchor_path)), full_checkpoint)
    verification = dict(passed=True, onnx_sha256=sha(graph_path), source_head_sha256=sha(args.checkpoint),
        full_checkpoint_sha256=sha(full_checkpoint), folded_actual_vectors=vectors,
        folded_logits_max_abs=maximum, actual_cuda_onnx_controls=controls,
        scope='Actual folded CUDA logits across all11111 fixed-val pooled embeddings and seven training-ROI full CUDA/ONNX controls. Not quantized/BPU accuracy.')
    (export / 'verification.json').write_text(json.dumps(verification, indent=2))
    config = dict(model_parameters=dict(onnx_model=str(graph_path.resolve()), march='nash-m',
        working_dir=str((args.output / 'build').resolve()), output_model_file_prefix='fcos_six_residual'),
        input_parameters=dict(input_name='images_normalized_yuv444', input_shape='1x3x224x224',
            input_type_rt='nv12', input_type_train='yuv444', input_layout_train='NCHW', mean_value='128.0', scale_value='0.0078125'),
        calibration_parameters=dict(cal_data_dir=str(calibration.resolve()), calibration_type='max', per_channel=True),
        compiler_parameters=dict(compile_mode='latency', core_num=1, optimize_level='O1',
            input_source={'images_normalized_yuv444': 'pyramid'}, jobs=1))
    (args.output / 'compile.yaml').write_text(json.dumps(config, indent=2))
    job = dict(compiled=False, model_kind='six_residual_roi_classifier', classes=CLASSES,
        source_head_sha256=sha(args.checkpoint), checkpoint_sha256=sha(full_checkpoint), onnx_sha256=sha(graph_path),
        data_manifest_sha256=saved['data_manifest_sha256'], calibration=records, verification=verification,
        calibration_scope='64originaltrain ROIs:8per requested class plus16verified nontargets, max2per parent. No heldout or vehicle calibration.',
        source_sha256=sha(__file__), scope='Private nash-m PTQ candidate, pure6logit residual correction. Requires real compiler placement and board precision/latency; production unchanged.')
    (args.output / 'job.json').write_text(json.dumps(job, indent=2))
    (args.output / 'source.py').write_bytes(Path(__file__).read_bytes())
    print(json.dumps(dict(output=str(args.output), calibration_objects=len(records), verification=verification)), flush=True)


if __name__ == '__main__':
    main()
