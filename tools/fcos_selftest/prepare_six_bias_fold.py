#!/usr/bin/env python3
"""Fold a train-only measured output shift into one saved PTQ head bias."""
import argparse
import copy
import hashlib
import json
import os
from pathlib import Path
import shutil

import numpy as np
import onnx
from onnx import numpy_helper

ROOT = Path(__file__).resolve().parents[2]
WORK = ROOT / 'runtime/fcos_goal_20261108'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    source = WORK / 'ptq_six_default_calibration'
    calibration_path = WORK / 'six_default_output_bias_calibration/calibration.json'
    calibration = json.loads(calibration_path.read_bytes())
    measured = json.loads((WORK / 'six_default_calibration_postcompile/comparison.json').read_bytes())
    source_job = json.loads((source / 'job.json').read_bytes())
    config = json.loads((source / 'compile.yaml').read_bytes())
    source_hbm = source / 'build/fcos_six_residual.hbm'
    if (calibration['status'] != 'calibrated_train_only' or calibration['kind'] != 'six'
            or calibration['samples'] != 64 or len(source_job['calibration']) != 64
            or sha(source_hbm) != calibration['model_sha256']
            or measured['model_sha256'] != calibration['model_sha256']
            or source_job['onnx_sha256'] != calibration['float_onnx_sha256']):
        raise ValueError('Actual default HBM and matching original64 train-only correction required')
    for row in source_job['calibration']:
        if sha(row['calibration_file']) != row['tensor_sha256']:
            raise ValueError('Original training calibration changed')
    delta = -np.asarray(calibration['offsets'], dtype=np.float32)
    if delta.shape != (1, 6) or not np.isfinite(delta).all():
        raise ValueError('Expected six finite measured mean shifts')
    original_path = source / 'build/fcos_six_residual_ptq_model.onnx'
    original = onnx.load(str(original_path))
    model = copy.deepcopy(original)
    nodes = {node.name: node for node in model.graph.node}
    conv = nodes['/classifier/delta/Conv']
    add = nodes['/classifier/Add']
    reshape = nodes['/Flatten']
    if (conv.op_type != 'Conv' or conv.input[2] != 'classifier.delta.bias'
            or list(conv.output) != [add.input[1]] or add.op_type != 'Add'
            or list(add.output) != [reshape.input[0]] or reshape.op_type != 'Reshape'
            or list(reshape.output) != ['six_class_logits']):
        raise ValueError('Expected uncalibrated linear Conv -> Add -> Reshape output path')
    consumers = [node.name for node in model.graph.node if conv.output[0] in node.input]
    bias_users = [node.name for node in model.graph.node if conv.input[2] in node.input]
    if consumers != [add.name] or bias_users != [conv.name]:
        raise ValueError('Bias must affect only the final uncalibrated classifier output')
    bias = next(value for value in model.graph.initializer if value.name == conv.input[2])
    before = numpy_helper.to_array(bias).copy()
    if before.dtype != np.float32 or before.shape != (6,):
        raise ValueError('Expected six FP32 saved PTQ bias values')
    after = before + delta[0]
    bias.CopyFrom(numpy_helper.from_array(after, bias.name))
    changed = []
    for old, new in zip(original.graph.initializer, model.graph.initializer):
        if old.SerializeToString() != new.SerializeToString():
            changed.append(old.name)
    control = copy.deepcopy(model)
    next(value for value in control.graph.initializer if value.name == bias.name).CopyFrom(
        next(value for value in original.graph.initializer if value.name == bias.name))
    if changed != [bias.name] or control.SerializeToString() != original.SerializeToString():
        raise ValueError('Only the final six-element bias may change; nodes/scales/weights must remain exact')
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    destination = out / 'fcos_six_residual_bias_corrected_ptq.onnx'
    onnx.save(model, str(destination))
    config['model_parameters']['working_dir'] = str(out / 'build')
    if config['compiler_parameters']['optimize_level'] != 'O0':
        raise ValueError('Retain original measured O0 optimization')
    (out / 'compile.yaml').write_text(json.dumps(config, indent=2))
    shutil.copyfile(source / 'job.json', out / 'job.json')
    shutil.copytree(source / 'export', out / 'export', copy_function=os.link)
    proof = dict(passed=True, source_ptq_sha256=sha(original_path), output_sha256=sha(destination),
        source_hbm_sha256=sha(source_hbm), train_calibration_sha256=sha(calibration_path),
        samples=64, method='Subtract mean(BPU logits - original float logits) measured only on original training crops',
        changed_initializers=changed, original_bias=before.tolist(), corrected_bias=after.tolist(),
        requested_output_shift=delta[0].tolist(), actual_bias_shift=(after-before).tolist(),
        all_other_graph_bytes_exact=True, weights_and_calibration_exact=True, no_recalibration=True,
        scope='PTQ bias correction toward the unchanged original float teacher. No validation-fit parameters or CPU runtime correction. Compiled rounding and actual11111 ROI accuracy must still be measured.')
    (out / 'verification.json').write_text(json.dumps(proof, indent=2))
    (out / 'source.py').write_bytes(Path(__file__).read_bytes())
    print(json.dumps(proof), flush=True)


if __name__ == '__main__':
    main()
