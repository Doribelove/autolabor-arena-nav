#!/usr/bin/env python3
"""Extract the clean six-class head and check full CUDA/ONNX inference."""
import argparse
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
from train_native import ROOT, CLASSES


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--checkpoint', type=Path, required=True)
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    torch.set_num_threads(4)
    cv2.setNumThreads(1)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    saved = torch.load(str(args.checkpoint), map_location='cpu')
    if (saved['model_kind'] != 'six_exclusive_classes_plus_binary_presence'
            or saved['data_manifest_sha256'] != sha(args.data / 'manifest.json')):
        raise ValueError('Expected clean identity-filtered actual six-class fit')
    source = ROOT / 'runtime/fcos_selftest_20261107/Heal-main'
    original = build_refiner(source).cuda().eval()
    original.classifier = torch.nn.Conv2d(384, 7, 1).cuda()
    original.load_state_dict(saved['state_dict'], strict=True)
    model = build_refiner(source).cuda().eval()
    model.classifier = torch.nn.Conv2d(384, 6, 1).cuda()
    state = {name: value[:6].clone() if name.startswith('classifier.') else value
             for name, value in saved['state_dict'].items()}
    model.load_state_dict(state, strict=True)
    objects = SixObjects(args.data)
    selected = [next(row for row in objects.rows if row['target'] == category) for category in range(6)]
    inputs = torch.stack([crop_tensor(cv2.imread(str(args.data / row['file_name'])), row['box'], context=1.4)
                          for row in selected]).cuda()
    with torch.no_grad():
        expected = original(inputs)[:, :6]
        actual = model(inputs)
        torch.testing.assert_close(actual, expected, atol=1e-5, rtol=1e-5)
    args.output.mkdir(parents=True, exist_ok=False)
    checkpoint = args.output / 'fitted_six_class.pt'
    torch.save(dict(state_dict={name: value.detach().cpu() for name, value in model.state_dict().items()},
        classes=CLASSES, trained=True, model_kind='six_exclusive_roi_classifier',
        data_manifest_sha256=saved['data_manifest_sha256'],
        source_checkpoint_sha256=sha(args.checkpoint), person_is_trash=False,
        scope='Clean six-way classification branch, before target-presence score. Original source fit six_class_only validation applies; not selected for production.'), checkpoint)
    graph = args.output / 'six_class_refiner.onnx'
    torch.onnx.export(model, inputs[:1], str(graph), opset_version=13, do_constant_folding=True,
        input_names=['normalized_yuv444'], output_names=['six_class_logits'])
    onnx.checker.check_model(onnx.load(str(graph)))
    options = ort.SessionOptions()
    options.intra_op_num_threads = 4
    options.inter_op_num_threads = 1
    session = ort.InferenceSession(str(graph), options, providers=['CPUExecutionProvider'])
    controls = []
    for i, row in enumerate(selected):
        with torch.no_grad():
            expected_row = model(inputs[i:i + 1]).cpu().numpy()
        output = session.run(None, {'normalized_yuv444': inputs[i:i + 1].cpu().numpy()})[0]
        np.testing.assert_allclose(output, expected_row, atol=1e-4, rtol=1e-4)
        controls.append(dict(source_class=row['target'], file_name=row['file_name'],
            cuda_onnx_max_abs=float(np.max(np.abs(output - expected_row)))))
    report = dict(status='complete', classes=CLASSES, person_is_trash=False,
        source_checkpoint_sha256=sha(args.checkpoint), output_checkpoint_sha256=sha(checkpoint),
        onnx_sha256=sha(graph), output_shape=[1, 6], input_shape=[1, 3, 224, 224],
        removed_presence_channel_max_abs=float((actual - expected).abs().max()), controls=controls,
        data_manifest_sha256=sha(args.data / 'manifest.json'), source_sha256=sha(__file__),
        scope='Six true training-object CUDA/ONNX controls and unchanged learned six-logit branch. FP32 export for future nash-m PTQ; no HBM, board profiling, final-test or vehicle claim.')
    (args.output / 'export.json').write_text(json.dumps(report, indent=2))
    (args.output / 'export_source.py').write_bytes(Path(__file__).read_bytes())
    print(json.dumps(report), flush=True)


if __name__ == '__main__':
    main()
