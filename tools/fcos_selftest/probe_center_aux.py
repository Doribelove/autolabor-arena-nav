#!/usr/bin/env python3
"""Actual tiny-target gradients and ONNX probe of a frozen-FCOS auxiliary head."""
import argparse
import hashlib
import json
from pathlib import Path
import time

import cv2
import numpy as np
import onnx
import onnxruntime as ort
import torch

from native_center_aux import FrozenFcosCenterAux, CombinedExport, make_targets, target_batch, auxiliary_loss, decode_auxiliary
from native_float import build_model, checkpoint_with_metadata
from train_native import ROOT
from train_resolution import ResolutionSamples


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--checkpoint', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--steps', type=int, default=200)
    args = parser.parse_args()
    torch.manual_seed(20261108)
    torch.set_num_threads(4)
    cv2.setNumThreads(1)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    dataset = ResolutionSamples(args.data, 'train', 1280)
    selected = []
    for category in [0, 1]:
        choices = []
        for index, row in enumerate(dataset.rows):
            scale = min(1280 / row['width'], 1280 / row['height'])
            for box in dataset.boxes[row['id']]:
                width, height = (box[2] - box[0]) * scale, (box[3] - box[1]) * scale
                if box[4] == category and max(width, height) <= 160 and (category != 0 or min(width, height) < 4):
                    choices.append(index)
                    break
        if not choices:
            raise ValueError('Need a true tiny cigarette and a small paper training photo')
        selected.append(choices[0])
    args.output.mkdir(parents=True, exist_ok=False)
    items = [dataset[index] for index in selected]
    images = torch.stack([row['img'] for row in items]).cuda()
    target_rows = [make_targets(row['boxes'].numpy(), row['labels'].numpy(), row['supervised'].numpy(),
        size=1280, valid_size=row['size']) for row in items]
    targets = target_batch(target_rows, 'cuda')
    state, metadata = checkpoint_with_metadata(args.checkpoint)
    if metadata['architecture'] != 'official':
        raise ValueError('Expected unmodified official FCOS architecture')
    base = build_model(ROOT / 'runtime/fcos_selftest_20261107/Heal-main').cuda().eval()
    base.load_state_dict(state, strict=True)
    with torch.no_grad():
        original = [value.detach().cpu().clone() for group in base({'img': images}) for value in group]
    model = FrozenFcosCenterAux(base).cuda().train()
    with torch.no_grad():
        joined = model.full_forward(images)
        for expected, actual in zip(original, joined[:15]):
            torch.testing.assert_close(expected, actual.cpu(), rtol=0, atol=0)
        low, high = model.features(images)
    if low.shape != (2, 32, 320, 320) or high.shape != (2, 120, 160, 160):
        raise ValueError('Unexpected actual backbone/FPN source geometry')
    optimizer = torch.optim.AdamW(model.auxiliary.parameters(), lr=.001, weight_decay=.0001)
    trace, started = [], time.monotonic()
    for step in range(args.steps):
        optimizer.zero_grad(set_to_none=True)
        outputs = model.auxiliary(low, high)
        outputs[0].retain_grad()
        losses = auxiliary_loss(outputs, targets)
        loss = sum(losses.values())
        if not torch.isfinite(loss):
            raise ValueError('Nonfinite actual auxiliary loss')
        loss.backward()
        gradients = [parameter.grad for parameter in model.auxiliary.parameters() if parameter.grad is not None]
        if not gradients or not all(torch.isfinite(value).all() for value in gradients):
            raise ValueError('Missing or nonfinite actual auxiliary gradient')
        ignored = outputs[0].grad[targets['known'] == 0]
        ignored_max = float(ignored.abs().max()) if ignored.numel() else 0.
        if ignored_max != 0. or any(parameter.grad is not None for parameter in model.base.parameters()):
            raise ValueError('Frozen or unknown-source gradients changed')
        norm = torch.nn.utils.clip_grad_norm_(model.auxiliary.parameters(), 10.)
        if not torch.isfinite(norm):
            raise ValueError('Nonfinite actual auxiliary gradient norm')
        optimizer.step()
        if step % 25 == 0 or step == args.steps - 1:
            trace.append(dict(step=step, losses={name: float(value.detach()) for name, value in losses.items()},
                gradient_norm=float(norm), finite_gradient_tensors=len(gradients), unknown_heatmap_gradient_max=ignored_max,
                mean_probability_at_training_gt_centers=float(outputs[0].sigmoid()[targets['heatmap'] == 1].mean()),
                elapsed_s=time.monotonic() - started))
            print(json.dumps(trace[-1]), flush=True)
    model.eval()
    for name, value in model.base.state_dict().items():
        if not torch.equal(value.cpu(), state[name].cpu()):
            raise ValueError('Original FCOS tensor changed during auxiliary updates: ' + name)
    with torch.no_grad():
        joined = model.full_forward(images)
        for expected, actual in zip(original, joined[:15]):
            torch.testing.assert_close(expected, actual.cpu(), rtol=0, atol=0)
    # Export only the new head first; inputs are actual frozen CUDA features.
    head_graph = args.output / 'auxiliary.onnx'
    torch.onnx.export(model.auxiliary, (low[:1], high[:1]), str(head_graph), opset_version=13,
        input_names=['backbone_s4', 'bifpn_s8'], output_names=['small_heatmap_s4', 'small_offset_s4', 'small_log_size_s4'],
        do_constant_folding=True)
    onnx.checker.check_model(onnx.load(str(head_graph)))
    options = ort.SessionOptions()
    options.intra_op_num_threads = 4
    options.inter_op_num_threads = 1
    session = ort.InferenceSession(str(head_graph), options, providers=['CPUExecutionProvider'])
    checks = []
    for index in range(2):
        with torch.no_grad():
            expected = [value.cpu().numpy() for value in model.auxiliary(low[index:index + 1], high[index:index + 1])]
        actual = session.run(None, {'backbone_s4': low[index:index + 1].cpu().numpy(), 'bifpn_s8': high[index:index + 1].cpu().numpy()})
        errors = []
        for a, b in zip(actual, expected):
            np.testing.assert_allclose(a, b, atol=.001, rtol=.001)
            errors.append(float(np.abs(a - b).max()))
        checks.append(dict(training_source=dataset.rows[selected[index]]['file_name'], max_abs_per_output=errors))
    full_graph = args.output / 'combined_fcos_auxiliary.onnx'
    names = [kind + '_s' + str(stride) for kind in ['cls', 'ltrb', 'centerness'] for stride in [8, 16, 32, 64, 128]]
    names += ['small_heatmap_s4', 'small_offset_s4', 'small_log_size_s4']
    torch.onnx.export(CombinedExport(model).eval(), images[:1], str(full_graph), opset_version=13,
        input_names=['images_normalized_yuv444'], output_names=names, do_constant_folding=True)
    graph = onnx.load(str(full_graph))
    for output, value in zip(graph.graph.output, joined):
        del output.type.tensor_type.shape.dim[:]
        for dimension in value.shape:
            output.type.tensor_type.shape.dim.add().dim_value = int(dimension if output.type.tensor_type.shape.dim else 1)
        # Export input batch is1; joined above also tested a true two-image batch.
        output.type.tensor_type.shape.dim[0].dim_value = 1
    onnx.checker.check_model(graph)
    onnx.save(graph, str(full_graph))
    # Compare the actual complete normalized graph, not just its new branch.
    complete = ort.InferenceSession(str(full_graph), options, providers=['CPUExecutionProvider'])
    with torch.no_grad():
        expected = [value.cpu().numpy() for value in model.full_forward(images[:1])]
    actual = complete.run(None, {'images_normalized_yuv444': images[:1].cpu().numpy()})
    full_errors = []
    for a, b in zip(actual, expected):
        np.testing.assert_allclose(a, b, atol=.002, rtol=.002)
        full_errors.append(float(np.abs(a - b).max()))
    torch.save(dict(state_dict=model.state_dict(), model_kind='fcos_center_aux_s4', fit_completed=False,
        status='two_training_frame_probe_only', base_checkpoint=metadata,
        training_manifest_sha256=sha(args.data / 'manifest.json'), steps=args.steps), args.output / 'probe.pt')
    report = dict(passed=True, original15_output_tensors_exactly_unchanged=True,
        original_fcos_parameters_and_buffers_exactly_unchanged=True, trainable_parameters=sum(p.numel() for p in model.auxiliary.parameters()),
        base_checkpoint=metadata, training_manifest_sha256=sha(args.data / 'manifest.json'),
        source_files=[dataset.rows[i]['file_name'] for i in selected],
        actual_tiny_positive_centers=[row['tiny_centers'] for row in target_rows],
        target_collisions=[row['collisions'] for row in target_rows],
        shapes=dict(backbone_s4=list(low.shape), bifpn_s8=list(high.shape), auxiliary=[list(v.shape) for v in joined[15:]]),
        trace=trace, auxiliary_onnx_checks=checks, combined_onnx_max_abs=full_errors,
        auxiliary_onnx_sha256=sha(head_graph), combined_onnx_sha256=sha(full_graph),
        source_sha256={str(path): sha(path) for path in [Path(__file__), Path(__file__).with_name('native_center_aux.py')]},
        elapsed_s=time.monotonic() - started,
        scope='Two training-frame learnability/gradient/frozen-original/output/export probe. Not validation AP, full training, HBM, BPU latency or vehicle acceptance. Original final tests/production unchanged.')
    (args.output / 'probe.json').write_text(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
