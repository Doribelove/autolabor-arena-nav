#!/usr/bin/env python3
"""Export an actual six-class checkpoint at a measured square resolution.

Uses train-only full frames and explicit compiler normalization. This prepares
an isolated experiment; it never selects a ROS model or starts cameras.
"""
import argparse
import collections
import copy
import hashlib
import json
from pathlib import Path
import shutil

import cv2
import numpy as np
import onnx
from onnx import helper, numpy_helper
import onnxruntime as ort
import torch

from native_float import build_model, checkpoint_with_metadata
from train_native import CLASSES, ROOT, nv12_tensor


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


class ExportModel(torch.nn.Module):
    def __init__(self, model):
        super().__init__()
        self.model = model

    def forward(self, normalized_yuv444):
        return tuple(value for group in self.model({'img': normalized_yuv444}) for value in group)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--checkpoint', type=Path, required=True)
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--source', type=Path, default=ROOT / 'runtime/fcos_selftest_20261107/Heal-main')
    parser.add_argument('--size', type=int, required=True, choices=[896, 1280, 1536])
    parser.add_argument('--float-reference', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--target-calibration-per-class', type=int, choices=[0,4,8], default=0,
                        help='Include this many supplied train frames per non-person class within the existing eight-per-class recipe')
    args = parser.parse_args()
    torch.set_num_threads(4)
    cv2.setNumThreads(1)
    torch.backends.cuda.matmul.allow_tf32 = False
    torch.backends.cudnn.allow_tf32 = False
    reference = json.loads((args.float_reference / 'comparison.json').read_bytes())
    if reference['checkpoint']['sha256'] != sha(args.checkpoint) or reference['parameters']['input_size'] != args.size:
        raise ValueError('Expected the actual fixed-weight resolution reference')
    if reference['annotations_sha256'] != sha(args.data / 'instances_val.json'):
        raise ValueError('Validation partition changed')
    doc = json.loads((args.data / 'instances_train.json').read_bytes())
    by_image = collections.defaultdict(list)
    for row in doc['annotations']:
        by_image[row['image_id']].append(row['category_id'] - 1)
    # Source full views only. Supplied target pictures are permitted only from
    # the audited train split; validation and test pictures are never candidates.
    eligible = [row for row in doc['images'] if row['source'] not in ['taco_hard_crop', 'local_task_review']]
    selected, seen, groups = [], set(), collections.Counter()
    for category in range(6):
        candidates = [row for row in eligible if category in by_image[row['id']]]
        candidates.sort(key=lambda row: hashlib.sha256(row['file_name'].encode()).hexdigest())
        count = 0
        target_count = 0
        if args.target_calibration_per_class and category != 5:
            requested = args.target_calibration_per_class
            candidates.sort(key=lambda row: (row.get('source_domain') != 'vehicle_20261108',
                                             hashlib.sha256(row['file_name'].encode()).hexdigest()))
        else:
            requested = 0
        for row in candidates:
            if count == 8:
                break
            if row['id'] in seen or groups[row['group']] >= 8:
                continue
            is_target = row.get('source_domain') == 'vehicle_20261108'
            if requested and is_target and target_count >= requested:
                continue
            if requested and not is_target and count-target_count >= 8-requested:
                continue
            selected.append(dict(row, calibration_stratum=category))
            seen.add(row['id'])
            groups[row['group']] += 1
            count += 1
            target_count += int(is_target)
        if count != 8:
            raise ValueError('Not enough distinct train full frames for class %d' % category)
        if requested and target_count != requested:
            raise ValueError('Supplied train calibration quota was not met')
    negatives = sorted((row for row in eligible if not by_image[row['id']] and
        row['source'] == 'taco_natural_negative'), key=lambda row: hashlib.sha256(row['file_name'].encode()).hexdigest())
    selected.extend(dict(row, calibration_stratum='known_nonfocus_scene') for row in negatives[:16])
    if len(selected) != 64 or len({row['id'] for row in selected}) != 64:
        raise ValueError('Expected48positive and16reviewed negative train full frames')
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    exported = output / 'export'
    exported.mkdir()
    snapshot = exported / 'checkpoint.pt'
    shutil.copyfile(args.checkpoint, snapshot)
    state, checkpoint = checkpoint_with_metadata(snapshot)
    model = build_model(args.source, architecture=checkpoint['architecture'])
    model.load_state_dict(state, strict=True)
    strides = tuple(model.head.out_strides)
    model = ExportModel(model).cuda().eval()
    calibration = output / 'calibration_npy'
    calibration.mkdir()
    records = []
    for index, row in enumerate(selected):
        path = args.data / row['file_name']
        image = cv2.imread(str(path))
        if image is None or image.shape[:2] != (row['height'], row['width']):
            raise ValueError('Calibration source geometry changed')
        scale = min(args.size / row['width'], args.size / row['height'])
        width, height = round(row['width'] * scale), round(row['height'] * scale)
        padded = np.zeros((args.size, args.size, 3), np.uint8)
        padded[:height, :width] = cv2.resize(image, (width, height), interpolation=cv2.INTER_LINEAR)
        tensor = nv12_tensor(padded)[None].numpy()
        destination = calibration / ('%03d.npy' % index)
        np.save(destination, tensor)
        records.append(dict(file_name=row['file_name'], source=row['source'], group=row['group'], split='train',
            source_sha256=sha(path), tensor_sha256=sha(destination), file=str(destination),
            calibration_stratum=row['calibration_stratum'], supervised_classes=row['supervised_classes']))
    original = exported / 'torch_original.onnx'
    names = ['%s_s%d' % (kind, stride) for kind in ['cls', 'ltrb', 'centerness'] for stride in strides]
    sample = torch.from_numpy(np.load(records[0]['file'])).cuda()
    torch.onnx.export(model, sample, str(original), opset_version=13, do_constant_folding=True,
        input_names=['images_normalized_yuv444'], output_names=names)
    graph = onnx.load(str(original))
    with torch.no_grad():
        actual_shapes = [list(value.shape) for value in model(sample)]
    for value, shape in zip(graph.graph.output, actual_shapes):
        del value.type.tensor_type.shape.dim[:]
        for dimension in shape:
            value.type.tensor_type.shape.dim.add().dim_value = dimension
    graph = onnx.shape_inference.infer_shapes(graph, strict_mode=True)
    onnx.save(graph, str(original))
    # Batch-independent spatial Resize prevents HMCT's calibration batching
    # from trying to resize the batch axis to a constant one.
    shapes = {value.name: [dim.dim_value for dim in value.type.tensor_type.shape.dim]
        for value in [*graph.graph.input, *graph.graph.output, *graph.graph.value_info]}
    resize_names = list(dict.fromkeys(name for node in graph.graph.node if node.op_type == 'Resize'
        for name in [node.input[0], node.output[0]]))
    # Torch exports shape subgraphs around Resize. ONNX shape inference can
    # leave their intermediate dimensions symbolic despite static model I/O.
    # Observe those exact tensors on a real training input before rewriting.
    probe = copy.deepcopy(graph)
    del probe.graph.output[:]
    for name in resize_names:
        probe.graph.output.append(helper.make_tensor_value_info(name, onnx.TensorProto.FLOAT, None))
    probe_options = ort.SessionOptions()
    probe_options.intra_op_num_threads = 4
    probe_options.inter_op_num_threads = 1
    probe_session = ort.InferenceSession(probe.SerializeToString(), probe_options, providers=['CPUExecutionProvider'])
    observed = probe_session.run(None, {'images_normalized_yuv444': sample.cpu().numpy()})
    for name, value in zip(resize_names, observed):
        shapes[name] = list(value.shape)
    (exported / 'observed_resize_shapes.json').write_text(json.dumps(
        {name: shapes[name] for name in resize_names}, indent=2))
    del probe_session, observed, probe
    changed = []
    for node in graph.graph.node:
        if node.op_type != 'Resize':
            continue
        source, target = shapes.get(node.input[0]), shapes.get(node.output[0])
        attrs = {attr.name: helper.get_attribute_value(attr) for attr in node.attribute}
        if (not source or not target or len(source) != 4 or len(target) != 4 or
            target != [source[0], source[1], source[2] * 2, source[3] * 2] or
            attrs.get('mode') != b'linear' or attrs.get('coordinate_transformation_mode') != b'half_pixel'):
            raise ValueError('Unverified resize: ' + node.name)
        scale_name = node.name + '/spatial_scales'
        graph.graph.initializer.append(numpy_helper.from_array(np.array([1, 1, 2, 2], np.float32), scale_name))
        values = [node.input[0], node.input[1] if len(node.input) > 1 else '', scale_name]
        del node.input[:]
        node.input.extend(values)
        changed.append(dict(name=node.name, input_shape=source, output_shape=target))
    if len(changed) != 24:
        raise ValueError('Unexpected FCOS Resize count')
    onnx.helper.set_model_props(graph, {'conbine.input_contract': 'normalized_yuv444',
        'conbine.checkpoint_sha256': checkpoint['sha256'], 'conbine.input_size': str(args.size)})
    onnx.checker.check_model(graph)
    destination = exported / 'fcos_selftest6.onnx'
    onnx.save(graph, str(destination))
    options = ort.SessionOptions()
    options.intra_op_num_threads = 4
    options.inter_op_num_threads = 1
    before = ort.InferenceSession(str(original), options, providers=['CPUExecutionProvider'])
    after = ort.InferenceSession(str(destination), options, providers=['CPUExecutionProvider'])
    checks = []
    with torch.no_grad():
        for index in [0, 8, 48]:
            array = np.load(records[index]['file'])
            expected = [value.cpu().numpy() for value in model(torch.from_numpy(array).cuda())]
            first = before.run(None, {'images_normalized_yuv444': array})
            second = after.run(None, {'images_normalized_yuv444': array})
            for one, two, value in zip(first, second, expected):
                np.testing.assert_array_equal(one, two)
                np.testing.assert_allclose(two, value, atol=1e-3, rtol=1e-3)
            checks.append(dict(file_name=records[index]['file_name'],
                cuda_onnx_max_abs=max(float(np.max(np.abs(one - two))) for one, two in zip(second, expected)),
                resize_rewrite_max_abs=0.))
    proof = dict(passed=True, output_sha256=sha(destination), checkpoint_sha256=sha(snapshot),
        resize_nodes=changed, checks=checks, source_onnx_sha256=sha(original),
        scope='Three actual train images, CUDA FP32/ONNX and exact float Resize rewrite equivalence. No quantization or board performance claim.')
    (exported / 'verification.json').write_text(json.dumps(proof, indent=2))
    export = dict(classes=CLASSES, checkpoint_sha256=sha(snapshot), onnx_sha256=sha(destination),
        architecture=checkpoint['architecture'], strides=strides, input_size=args.size,
        input_contract='normalized_yuv444', runtime_preprocessing=dict(mean=128., scale=.0078125),
        verification=proof, compiled=False, board_verified=False, calibration=records)
    (exported / 'export.json').write_text(json.dumps(export, indent=2))
    config = dict(model_parameters=dict(onnx_model=str(destination), march='nash-m', working_dir=str(output / 'build'),
        output_model_file_prefix='fcos_selftest6'), input_parameters=dict(input_name='images_normalized_yuv444',
        input_shape='1x3x%dx%d' % (args.size, args.size), input_type_rt='nv12', input_type_train='yuv444',
        input_layout_train='NCHW', mean_value='128.0', scale_value='0.0078125'),
        calibration_parameters=dict(cal_data_dir=str(calibration), calibration_type='max', per_channel=True),
        compiler_parameters=dict(compile_mode='latency', core_num=1, optimize_level='O1',
            input_source={'images_normalized_yuv444': 'pyramid'}, jobs=1))
    (output / 'compile.yaml').write_text(json.dumps(config, indent=2))
    (output / 'job.json').write_text(json.dumps(dict(export=export, proof=proof, calibration=records,
        data=str(args.data.resolve()), data_manifest_sha256=sha(args.data / 'manifest.json'),
        train_annotations_sha256=sha(args.data / 'instances_train.json'),
        float_reference=str(args.float_reference.resolve()), float_reference_sha256=sha(args.float_reference / 'comparison.json'),
        source_sha256=sha(__file__), environment=dict(torch=torch.__version__, opencv=cv2.__version__, numpy=np.__version__),
        scope='Private fixed-weight full-view resolution PTQ experiment; only train full frames used for calibration. No production selection, sensors or final-test scoring.'), indent=2))
    (output / 'preparation_source.py').write_bytes(Path(__file__).read_bytes())
    print(json.dumps(dict(output=str(output), size=args.size, calibration_images=len(records),
        onnx_sha256=sha(destination), checks=checks)), flush=True)


if __name__ == '__main__':
    main()
