"""Offline BPU-exportable proposal refiner using the official FCOS backbone."""
import ast
import math
from pathlib import Path

import cv2
import numpy as np
import torch

from native_float import checkpoint_state, load_modules
from train_native import nv12_tensor


class Refiner(torch.nn.Module):
    def __init__(self, backbone):
        super().__init__()
        self.backbone = backbone
        self.pool = torch.nn.AdaptiveAvgPool2d(1)
        self.classifier = torch.nn.Conv2d(384, 3, 1)

    def forward(self, image):
        features = self.backbone(image)
        return self.classifier(self.pool(features[-1])).flatten(1)


def build_refiner(source, pretrained=None):
    source = Path(source)
    efficientnet = load_modules(source)[0]
    tree = ast.parse((source / 'configs/fcos_efficientnetb3/model.py').read_text())
    assignment = next(node for node in tree.body if isinstance(node, ast.Assign)
        and isinstance(node.targets[0], ast.Name) and node.targets[0].id == 'deploy_model')
    scope = dict(num_classes=6, bn_kwargs={})
    exec(compile(ast.Module(body=[assignment], type_ignores=[]), '<HEAL deploy_model>', 'exec'), scope)
    config = {key: value for key, value in scope['deploy_model']['backbone'].items() if key != 'type'}
    backbone = efficientnet(**config)
    if pretrained is not None:
        state = {key[len('backbone.'):]: value for key, value in checkpoint_state(pretrained).items()
                 if key.startswith('backbone.')}
        backbone.load_state_dict(state, strict=True)
    return Refiner(backbone)


def crop_tensor(bgr, box, context=1.4, offset=(0., 0.), size=224):
    """Square context crop with explicit black padding; native aspect retained."""
    x, y, right, bottom = map(float, box)
    if not np.isfinite([x, y, right, bottom, context, *offset]).all() or right <= x or bottom <= y or context < 1:
        raise ValueError('Invalid proposal crop')
    long_side = max(right - x, bottom - y)
    side = max(24, math.ceil(long_side * context))
    center_x = (x + right) / 2 + offset[0] * long_side
    center_y = (y + bottom) / 2 + offset[1] * long_side
    left, top = math.floor(center_x - side / 2), math.floor(center_y - side / 2)
    source_left, source_top = max(0, left), max(0, top)
    source_right, source_bottom = min(bgr.shape[1], left + side), min(bgr.shape[0], top + side)
    if source_right <= source_left or source_bottom <= source_top:
        raise ValueError('Proposal lies outside its source image')
    canvas = np.zeros((side, side, 3), np.uint8)
    target_x, target_y = source_left - left, source_top - top
    canvas[target_y:target_y + source_bottom - source_top, target_x:target_x + source_right - source_left] = bgr[source_top:source_bottom, source_left:source_right]
    resized = cv2.resize(canvas, (size, size), interpolation=cv2.INTER_LINEAR)
    return nv12_tensor(resized)
