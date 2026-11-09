#!/usr/bin/env python3
"""Export the selected trained center branch together with all original FCOS outputs."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import time

import cv2
import numpy as np
import onnx
from onnx import helper, numpy_helper
import onnxruntime as ort
import torch

from native_center_aux import FrozenFcosCenterAux, CombinedExport
from native_float import build_model, checkpoint_with_metadata
from train_native import ROOT

WORK = ROOT / 'runtime/fcos_goal_20261108'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    torch.set_num_threads(4)
    cv2.setNumThreads(1)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    args.output.mkdir(parents=True, exist_ok=False)
    exported = args.output / 'export'
    exported.mkdir()
    started = time.monotonic()
    parent = WORK / 'ptq_v4_1280_v2'
    parent_job = json.loads((parent / 'job.json').read_bytes())
    proof = parent_job['proof']
    if not proof['passed'] or proof['output_sha256'] != sha(parent / 'export/fcos_selftest6.onnx'):
        raise ValueError('Actual verified original1280 export required')
    auxiliary_path = WORK / 'train_center_aux_giou/best.pt'
    auxiliary = torch.load(str(auxiliary_path), map_location='cpu')
    training = json.loads((WORK / 'train_center_aux_giou/run.json').read_bytes())
    if training['status'] != 'float_training_complete' or auxiliary['epoch'] != training['best_epoch'] or auxiliary['epoch'] != 5:
        raise ValueError('Expected selected trained GIoU epoch5, not the two-frame memorization probe')
    base_path = WORK / 'train_v4_legacy_crops/best.pt'
    state, metadata = checkpoint_with_metadata(base_path)
    if sha(base_path) != parent_job['export']['checkpoint_sha256']:
        raise ValueError('Main export immutable base changed')
    base = build_model(ROOT / 'runtime/fcos_selftest_20261107/Heal-main').cuda().eval()
    base.load_state_dict(state, strict=True)
    model = FrozenFcosCenterAux(base).cuda().eval()
    model.auxiliary.load_state_dict(auxiliary['state_dict'], strict=True)
    records = parent_job['calibration']
    if len(records) != 64 or any(row['split'] != 'train' for row in records):
        raise ValueError('Original64 train-only full-frame calibration inputs required')
    for row in records:
        if sha(row['file']) != row['tensor_sha256'] or sha(Path(parent_job['data']) / row['file_name']) != row['source_sha256']:
            raise ValueError('Original calibration tensor/source changed')
    names = [kind + '_s' + str(stride) for kind in ['cls', 'ltrb', 'centerness'] for stride in base.head.out_strides]
    names += ['small_heatmap_s4', 'small_offset_s4', 'small_log_size_s4']
    sample = torch.from_numpy(np.load(records[0]['file'])).cuda()
    original = exported / 'torch_original.onnx'
    wrapper = CombinedExport(model).eval()
    torch.onnx.export(wrapper, sample, str(original), opset_version=13, do_constant_folding=True,
        input_names=['images_normalized_yuv444'], output_names=names)
    with torch.no_grad():
        observed_shapes = [list(value.shape) for value in model.full_forward(sample)]
    graph = onnx.load(str(original))
    for output, shape in zip(graph.graph.output, observed_shapes):
        del output.type.tensor_type.shape.dim[:]
        for dimension in shape:
            output.type.tensor_type.shape.dim.add().dim_value = dimension
    onnx.save(graph, str(original))
    options = ort.SessionOptions()
    options.intra_op_num_threads = 4
    options.inter_op_num_threads = 1
    resize_names = list(dict.fromkeys(name for node in graph.graph.node if node.op_type == 'Resize'
        for name in [node.input[0], node.output[0]]))
    probe = copy.deepcopy(graph)
    del probe.graph.output[:]
    for name in resize_names:
        probe.graph.output.append(helper.make_tensor_value_info(name, onnx.TensorProto.FLOAT, None))
    session = ort.InferenceSession(probe.SerializeToString(), options, providers=['CPUExecutionProvider'])
    observed = session.run(None, {'images_normalized_yuv444': sample.cpu().numpy()})
    shapes = {name: list(value.shape) for name, value in zip(resize_names, observed)}
    del session, probe, observed
    changed, nearest = [], []
    for node in graph.graph.node:
        if node.op_type != 'Resize':
            continue
        source, target = shapes[node.input[0]], shapes[node.output[0]]
        attrs = {attr.name: helper.get_attribute_value(attr) for attr in node.attribute}
        if target != [source[0], source[1], source[2] * 2, source[3] * 2]:
            raise ValueError('Unexpected actual spatial upsampling geometry')
        if attrs.get('mode') == b'nearest':
            if attrs.get('coordinate_transformation_mode') != b'asymmetric' or attrs.get('nearest_mode') != b'floor':
                raise ValueError('Unexpected auxiliary nearest upsample semantics')
            nearest.append(node.name)
            continue
        if attrs.get('mode') != b'linear' or attrs.get('coordinate_transformation_mode') != b'half_pixel':
            raise ValueError('Unexpected main FCOS resize semantics')
        name = node.name + '/verified_spatial_scales'
        graph.graph.initializer.append(numpy_helper.from_array(np.array([1, 1, 2, 2], np.float32), name))
        values = [node.input[0], node.input[1] if len(node.input) > 1 else '', name]
        del node.input[:]
        node.input.extend(values)
        changed.append(node.name)
    if len(changed) != 24 or len(nearest) != 1:
        raise ValueError('Expected24 original bilinear and1 auxiliary nearest resize')
    destination = exported / 'fcos_center6.onnx'
    onnx.helper.set_model_props(graph, {'conbine.input_contract': 'normalized_yuv444',
        'conbine.base_checkpoint_sha256': metadata['sha256'], 'conbine.auxiliary_checkpoint_sha256': sha(auxiliary_path),
        'conbine.input_size': '1280'})
    onnx.checker.check_model(graph)
    onnx.save(graph, str(destination))
    before = ort.InferenceSession(str(original), options, providers=['CPUExecutionProvider'])
    after = ort.InferenceSession(str(destination), options, providers=['CPUExecutionProvider'])
    checks = []
    for index in [0, 8, 48]:
        array = np.load(records[index]['file'])
        with torch.no_grad():
            tensor = torch.from_numpy(array).cuda()
            expected = [value.cpu().numpy() for value in model.full_forward(tensor)]
            unchanged = [value.cpu().numpy() for group in base({'img': tensor}) for value in group]
        for a, b in zip(unchanged, expected[:15]):
            np.testing.assert_array_equal(a, b)
        a = before.run(None, {'images_normalized_yuv444': array})
        b = after.run(None, {'images_normalized_yuv444': array})
        for original_value, rewritten, cuda in zip(a, b, expected):
            np.testing.assert_array_equal(original_value, rewritten)
            np.testing.assert_allclose(rewritten, cuda, atol=.002, rtol=.002)
        checks.append(dict(file_name=records[index]['file_name'], original15_cuda_exact=True,
            resize_rewrite_max_abs=0., per_output_cuda_onnx_max_abs=[float(np.max(np.abs(x - y))) for x, y in zip(b, expected)]))
    result = dict(passed=True, onnx_sha256=sha(destination), base_checkpoint_sha256=sha(base_path),
        auxiliary_checkpoint_sha256=sha(auxiliary_path), auxiliary_epoch=5, output_names=names, output_shapes=observed_shapes,
        rewritten_bilinear_nodes=changed, retained_nearest_nodes=nearest, checks=checks,
        parent_job_sha256=sha(parent / 'job.json'), elapsed_s=time.monotonic() - started,
        scope='Selected trained full18-output floating export; three actual train inputs CUDA/ONNX and exact main15/resize control. No quantization, compiled placement or board precision claim.')
    (exported / 'verification.json').write_text(json.dumps(result, indent=2))
    config = json.loads((parent / 'compile.yaml').read_bytes())
    config['model_parameters'].update(onnx_model=str(destination.resolve()), working_dir=str((args.output / 'build').resolve()),
        output_model_file_prefix='fcos_center6')
    config['calibration_parameters']['cal_data_dir'] = str((parent / 'calibration_npy').resolve())
    (args.output / 'compile.yaml').write_text(json.dumps(config, indent=2))
    job = dict(proof=result, calibration=records, data=parent_job['data'],
        data_manifest_sha256=parent_job['data_manifest_sha256'], source_sha256=sha(__file__),
        model_kind='full_fcos6_plus_trained_center_aux', checkpoint={'base':str(base_path), 'auxiliary':str(auxiliary_path)},
        final_test_used=False, board_verified=False)
    (args.output / 'job.json').write_text(json.dumps(job, indent=2))
    (args.output / 'source.py').write_bytes(Path(__file__).read_bytes())
    print(json.dumps(dict(passed=True, onnx_sha256=result['onnx_sha256'], output_count=len(names),
        elapsed_s=result['elapsed_s'])), flush=True)


if __name__ == '__main__':
    main()
