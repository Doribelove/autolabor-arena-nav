#!/usr/bin/env python3
"""Verify train-crop forward/backward and ONNX for a private ROI prototype."""
import argparse
import hashlib
import json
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
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--pretrained', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    torch.manual_seed(20261108)
    torch.set_num_threads(4)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    manifest = json.loads(args.manifest.read_bytes())
    data = Path(manifest['data'])
    selected = [next(row for row in manifest['records'] if row['target'] == c) for c in range(3)]
    inputs = []
    for row in selected:
        path = data / row['file_name']
        if sha(path) != row['sha256']:
            raise ValueError('Training pixels changed')
        bgr = cv2.imread(str(path))
        inputs.append(crop_tensor(bgr, row['bbox_xyxy']))
    batch = torch.stack(inputs).cuda()
    model = build_refiner(args.source, args.pretrained).cuda().train()
    for module in model.modules():
        if isinstance(module, torch.nn.modules.batchnorm._BatchNorm):
            module.eval()
    logits = model(batch)
    if tuple(logits.shape) != (3, 3) or not torch.isfinite(logits).all():
        raise ValueError('Invalid classifier output')
    loss = torch.nn.functional.cross_entropy(logits, torch.arange(3, device='cuda'))
    loss.backward()
    gradients = [parameter.grad for parameter in model.parameters() if parameter.grad is not None]
    if not gradients or not all(torch.isfinite(value).all() for value in gradients):
        raise ValueError('Non-finite classifier gradients')
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    model.eval()
    exported = out / 'refiner_untrained.onnx'
    torch.onnx.export(model, batch[:1], str(exported), input_names=['images_normalized_yuv444'],
        output_names=['class_logits'], opset_version=13, do_constant_folding=True)
    graph = onnx.load(str(exported))
    onnx.checker.check_model(graph)
    options = ort.SessionOptions()
    options.intra_op_num_threads = 4
    options.inter_op_num_threads = 1
    session = ort.InferenceSession(str(exported), options, providers=['CPUExecutionProvider'])
    checks = []
    with torch.no_grad():
        for index in range(3):
            value = batch[index:index + 1]
            expected = model(value).cpu().numpy()
            actual = session.run(None, {'images_normalized_yuv444': value.cpu().numpy()})[0]
            difference = float(np.max(np.abs(actual - expected)))
            if not np.isfinite(actual).all() or not np.allclose(actual, expected, atol=2e-4, rtol=1e-4):
                raise ValueError('Export differs from actual CUDA output')
            checks.append(dict(target=index, max_absolute_difference=difference))
    torch.save(dict(state_dict=model.state_dict(), classes=manifest['classes'],
        trained=False, initialization='Official FCOS COCO80 backbone; random 3-class head; no optimizer update.'), out / 'initialization.pt')
    report = dict(passed=True, trained=False, source_manifest_sha256=sha(args.manifest),
        pretrained_sha256=sha(args.pretrained), selected=selected, batch_shape=list(batch.shape),
        output_shape=list(logits.shape), loss=float(loss.detach()), finite_gradient_tensors=len(gradients),
        parameters=sum(parameter.numel() for parameter in model.parameters()),
        onnx_sha256=sha(exported), onnx_output_checks=checks,
        graph_operations=sorted({node.op_type for node in graph.graph.node}),
        architecture='Official HEAL FCOS EfficientNet-B3 backbone, last stride32/384 feature, global average pooling and 1x1 Conv 3-class head.',
        scope='Private float prototype. No classifier training/accuracy, HBM compilation, board timing, production use, or final-test evaluation established.',
        source_sha256={str(path): sha(path) for path in [Path(__file__), Path(__file__).with_name('native_refiner.py')]})
    (out / 'probe.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report))


if __name__ == '__main__':
    main()
