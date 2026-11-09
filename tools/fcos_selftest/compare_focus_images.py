#!/usr/bin/env python3
"""Run frozen float recipes on supplied images without training or GT."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import time

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont, ImageOps
import torch

from native_center_aux import CenterAuxHead, decode_auxiliary
from native_float import build_model, checkpoint_with_metadata
from native_refiner import build_refiner, crop_tensor
from fit_six_class_refiner import unique_objects
from train_center_aux import merge_focus
from train_native import ROOT, CLASSES, nv12_tensor
from surround.fcos_decode import decode

WORK = ROOT / 'runtime/fcos_goal_20261108'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def image_tensor(bgr, size):
    height, width = bgr.shape[:2]
    scale = min(size / width, size / height)
    w, h = max(1, round(width * scale)), max(1, round(height * scale))
    padded = np.zeros((size, size, 3), dtype=np.uint8)
    padded[:h, :w] = cv2.resize(bgr, (w, h), interpolation=cv2.INTER_LINEAR)
    tensor = nv12_tensor(padded)
    return tensor, (w / width, h / height), (w, h)


def render(rgb, predictions, path, threshold):
    image = Image.fromarray(rgb)
    scale = min(1., 1600 / max(image.size))
    if scale != 1:
        image = image.resize(tuple(round(value * scale) for value in image.size))
    draw = ImageDraw.Draw(image)
    font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', max(13, image.width // 90))
    colors = ['#ff6b35', '#edc948', '#59a14f', '#b07aa1', '#76b7b2', '#4e79a7']
    for row in predictions:
        if row['confidence'] < threshold:
            continue
        category = row['class_id']
        box = [value * scale for value in row['bbox_original']]
        draw.rectangle(box, outline=colors[category], width=3)
        text = '%s %.3f%s' % (CLASSES[category], row['confidence'], ' [not trash]' if category == 5 else '')
        origin = (box[0], max(0., box[1] - font.size - 4))
        bounds = draw.textbbox(origin, text, font=font)
        draw.rectangle(bounds, fill='black')
        draw.text(origin, text, font=font, fill=colors[category])
    image.save(path, quality=95)


@torch.no_grad()
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--images', type=Path, nargs='+', required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--display-confidence', type=float, default=.4)
    parser.add_argument('--include-six-class', action='store_true', help='Also run the clean mutually exclusive six-class head')
    parser.add_argument('--include-six-residual', action='store_true', help='Also run the newer six-way nonlinear correction candidate')
    parser.add_argument('--include-six-box', action='store_true', help='Also run the selected six-way residual classifier plus trained box correction')
    parser.add_argument('--recipes', nargs='+', choices=['full1536_roi','center1280_giou_roi','six_class1280','six_residual1280','six_box1280'], help='Evaluate only the explicitly enabled recipes listed here')
    parser.add_argument('--no-render', action='store_true', help='Retain actual predictions without writing per-image previews')
    args = parser.parse_args()
    if not .05 <= args.display_confidence <= 1:
        raise ValueError('Display threshold must be .05..1; all raw/refined predictions are retained')
    torch.set_num_threads(4)
    cv2.setNumThreads(1)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    state, base_metadata = checkpoint_with_metadata(WORK / 'train_v4_legacy_crops/best.pt')
    base = build_model(ROOT / 'runtime/fcos_selftest_20261107/Heal-main').cuda().eval()
    base.load_state_dict(state, strict=True)
    auxiliary_path = WORK / 'train_center_aux_giou/epoch_05.pt'
    saved = torch.load(str(auxiliary_path), map_location='cpu')
    if saved['epoch'] != 5 or not saved['fit_completed']:
        raise ValueError('Expected the frozen actual GIoU epoch5 snapshot')
    auxiliary = CenterAuxHead().cuda().eval()
    auxiliary.load_state_dict(saved['state_dict'], strict=True)
    recipes = [('full1536_roi', 1536, WORK / 'refiner_linear_v4_backbone/fitted.pt',
                WORK / 'refiner_v4_on_full1536/comparison.json'),
               ('center1280_giou_roi', 1280, WORK / 'refiner_realwaste_on1280/fitted.pt',
                WORK / 'center_aux_giou_epoch05_refined/comparison.json')]
    if args.include_six_class:
        recipes.append(('six_class1280', 1280, WORK / 'clean_six_class_export/fitted_six_class.pt',
            WORK / 'clean_six_class_export/export.json'))
    if args.include_six_residual:
        recipes.append(('six_residual1280', 1280, WORK / 'ptq_six_residual/export/full_float_model.pt',
            WORK / 'ptq_six_residual/export/verification.json'))
    if args.include_six_box:
        recipes.append(('six_box1280', 1280, WORK / 'ptq_six_residual/export/full_float_model.pt',
            WORK / 'ptq_six_residual/export/verification.json'))
    if args.recipes:
        if not set(args.recipes) <= {row[0] for row in recipes}:
            raise ValueError('Enable the requested six-way recipe with its include option')
        recipes = [row for row in recipes if row[0] in args.recipes]
    six_recipes = ['six_class1280', 'six_residual1280', 'six_box1280']
    models, identities, box_heads = {}, {}, {}
    for name, size, checkpoint, proof in recipes:
        reference = json.loads(proof.read_bytes())
        if name == 'six_class1280':
            expected_digest = reference['output_checkpoint_sha256']
        elif name in ['six_residual1280', 'six_box1280']:
            expected_digest = reference['full_checkpoint_sha256']
        else:
            expected_digest = reference['checkpoint_sha256']
        if sha(checkpoint) != expected_digest:
            raise ValueError('Frozen recipe refiner differs from measured validation')
        if name in ['six_residual1280', 'six_box1280']:
            from load_six_residual import load_folded_refiner
            model, _ = load_folded_refiner(checkpoint)
            model.cuda().eval()
        else:
            model = build_refiner(ROOT / 'runtime/fcos_selftest_20261107/Heal-main').cuda().eval()
            if name == 'six_class1280':
                model.classifier = torch.nn.Conv2d(384, 6, 1).cuda()
            model.load_state_dict(torch.load(str(checkpoint), map_location='cpu')['state_dict'], strict=True)
        models[name] = model
        identities[name] = dict(input_size=size, main_checkpoint=base_metadata,
            refiner_checkpoint_sha256=sha(checkpoint), validation_proof_sha256=sha(proof),
            auxiliary_checkpoint_sha256=sha(auxiliary_path) if size == 1280 else None)
        if name == 'six_box1280':
            from native_focus_box import FocusBoxHead
            box_path = WORK / 'train_six_box_giou/best.pt'
            box = torch.load(str(box_path), map_location='cpu')
            report_path = WORK / 'train_six_box_giou/smooth_l1_0300_coco.json'
            if (box['criterion'] != 'smooth_l1' or box['step'] != 300
                    or box['run']['classifier_checkpoint_sha256'] != sha(checkpoint)
                    or box['report_sha256'] != sha(report_path)):
                raise ValueError('Expected selected actual300-step box correction and matching six-way classifier')
            values = box['state_dict']
            head = FocusBoxHead(values['mean'].flatten(), values['scale'].flatten(), width=box['width'])
            head.load_state_dict(values, strict=True)
            box_heads[name] = head.cuda().eval()
            identities[name].update(box_head_checkpoint_sha256=sha(box_path), box_validation_report_sha256=sha(report_path))
    args.output.mkdir(parents=True, exist_ok=False)
    results = []
    for index, path in enumerate(args.images):
        digest = sha(path)
        with Image.open(path) as image:
            orientation = image.getexif().get(274, 1)
            rgb = np.asarray(ImageOps.exif_transpose(image).convert('RGB')).copy()
        bgr = np.ascontiguousarray(rgb[..., ::-1])
        row = dict(path=str(path.resolve()), sha256=digest, exif_orientation=orientation,
            oriented_size=[bgr.shape[1], bgr.shape[0]], recipes={})
        for name, size, _, _ in recipes:
            started = time.monotonic()
            tensor, scale, valid = image_tensor(bgr, size)
            input_sha = hashlib.sha256(tensor.numpy().tobytes()).hexdigest()
            features = base.backbone(tensor[None].cuda())
            pyramid = base.neck(features)
            raw_outputs = base.head(pyramid)
            raw = [value[0].float().cpu().numpy() for group in raw_outputs for value in group]
            detections = decode(raw, min_confidence=.05, strides=tuple(base.head.out_strides), input_size=size)
            sx, sy = scale
            w, h = valid
            for detection in detections:
                box = np.asarray(detection['bbox_model_px']).copy()
                box[[0, 2]] = np.clip(box[[0, 2]], 0, w) / sx
                box[[1, 3]] = np.clip(box[[1, 3]], 0, h) / sy
                detection['bbox_original'] = box.tolist()
            if size == 1280:
                extra = decode_auxiliary([value.cpu() for value in auxiliary(features[1], pyramid[0])],
                    scale, valid, row['oriented_size'])
                detections = merge_focus(detections, extra, scale, False)
            refined = copy.deepcopy(detections)
            pending = []
            for value in refined:
                if name not in six_recipes and value['class_id'] not in [0, 1]:
                    continue
                x, y, right, bottom = value['bbox_original']
                if right <= x or bottom <= y:
                    value['confidence'] = 0.
                    value['invalid_empty_proposal'] = True
                else:
                    pending.append(value)
            for first in range(0, len(pending), 32):
                batch = pending[first:first + 32]
                crops = [crop_tensor(bgr, value['bbox_original'], context=1.4) for value in batch]
                inputs = torch.stack(crops).cuda()
                if name in box_heads:
                    from native_spatial_refiner import crop_geometry, encode_box, decode_box, spatial_features
                    model = models[name]
                    raw = model.backbone(inputs)[-1]
                    probabilities = model.classifier(model.pool(raw)).flatten(1).softmax(1).cpu().numpy()
                    geometries = [crop_geometry(value['bbox_original']) for value in batch]
                    encoded = np.asarray([encode_box(value['bbox_original'], geometry)
                        for value, geometry in zip(batch, geometries)], np.float32)
                    corrections = box_heads[name](spatial_features(raw), torch.from_numpy(encoded).cuda()).cpu().numpy()
                else:
                    probabilities = models[name](inputs).softmax(1).cpu().numpy()
                for ordinal, (detection, probability) in enumerate(zip(batch, probabilities)):
                    detection['original_confidence'] = detection['confidence']
                    detection['refiner_probabilities'] = probability.tolist()
                    if name in six_recipes:
                        detection['detector_class_id'] = detection['class_id']
                        detection['class_id'] = int(probability.argmax())
                    detection['confidence'] *= float(probability[detection['class_id']])
                    if name in box_heads and detection['class_id'] in [0, 1] and np.any(corrections[ordinal]):
                        adjusted = encoded[ordinal].astype(np.float64) + corrections[ordinal].astype(np.float64)
                        detection['bbox_original'] = decode_box(adjusted, geometries[ordinal], bgr.shape[1], bgr.shape[0])
            if name in six_recipes:
                refined = unique_objects(refined)
            for detection in refined:
                detection['class_name'] = CLASSES[detection['class_id']]
                detection['is_trash'] = detection['class_id'] != 5
            preview = '%03d_%s.jpg' % (index, name)
            if not args.no_render:
                render(rgb, refined, args.output / preview, args.display_confidence)
            else:
                preview = None
            row['recipes'][name] = dict(predictions=refined, tensor_sha256=input_sha,
                preview=preview, float_processing_s=time.monotonic() - started)
        if sha(path) != digest:
            raise ValueError('Supplied source image changed during evaluation')
        results.append(row)
        print(json.dumps(dict(image=index, file_name=path.name, complete=True)), flush=True)
    report = dict(status='complete', training_eligible=False, input_role='independent_test_candidate_unlabeled',
        recipes=identities, display_confidence=args.display_confidence, results=results,
        source_sha256=sha(__file__),
        scope='Actual CUDA inference on supplied RGB only, source files unchanged. Explicit frozen recipe selection, no optimizer or annotation edits. No accuracy/metric-XY estimate without independent GT; these timings are not J6M/BPU latency.')
    (args.output / 'comparison.json').write_text(json.dumps(report, indent=2))
    (args.output / 'comparison_source.py').write_bytes(Path(__file__).read_bytes())


if __name__ == '__main__':
    main()
