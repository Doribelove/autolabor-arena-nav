"""Experimental fixed-shape BPU-compatible ROI classification and box head."""
import math

import numpy as np
import torch


def crop_geometry(box, context=1.4):
    x, y, right, bottom = map(float, box)
    if not np.isfinite([x, y, right, bottom, context]).all() or right <= x or bottom <= y or context < 1:
        raise ValueError('Invalid native proposal geometry')
    side = max(24, math.ceil(max(right - x, bottom - y) * context))
    left = math.floor((x + right) / 2 - side / 2)
    top = math.floor((y + bottom) / 2 - side / 2)
    return dict(left=left, top=top, side=side)


def encode_box(box, geometry):
    x, y, right, bottom = map(float, box)
    side = geometry['side']
    if right <= x or bottom <= y:
        raise ValueError('Invalid training object box')
    return np.array([((x + right) / 2 - geometry['left']) / side - .5,
        ((y + bottom) / 2 - geometry['top']) / side - .5,
        math.log((right - x) / side), math.log((bottom - y) / side)], np.float32)


def decode_box(values, geometry, width, height):
    values = np.asarray(values, np.float64)
    if values.shape != (4,) or not np.isfinite(values).all():
        raise ValueError('Invalid actual learned box output')
    cx = geometry['left'] + (values[0] + .5) * geometry['side']
    cy = geometry['top'] + (values[1] + .5) * geometry['side']
    # Numeric exponential bounds; resulting coordinates still use the actual
    # source image bounds. No GT, object score or navigation state is consulted.
    w, h = np.exp(np.clip(values[2:], -8, 2)) * geometry['side']
    return np.clip([cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2],
                   [0, 0, 0, 0], [width, height, width, height]).tolist()


def spatial_features(features):
    # Input224 -> backbone7x7. Constant AveragePool3/stride2 ->3x3; unlike a
    # dynamic adaptive pool, this maps directly to a fixed ONNX/BPU operation.
    return torch.nn.functional.avg_pool2d(features, kernel_size=3, stride=2).flatten(1)


class SpatialRefiner(torch.nn.Module):
    def __init__(self, backbone):
        super().__init__()
        self.backbone = backbone
        self.pool = torch.nn.AvgPool2d(3, stride=2)
        self.classifier = torch.nn.Conv2d(384 * 3 * 3, 11, 1)

    def forward(self, images):
        value = self.pool(self.backbone(images)[-1]).flatten(1)
        return self.classifier(value[:, :, None, None]).flatten(1)


OUTPUT_ROLES = ['cigarette_logit', 'paper_logit', 'other_logit',
    'cigarette_center_dx', 'cigarette_center_dy', 'cigarette_log_width', 'cigarette_log_height',
    'paper_center_dx', 'paper_center_dy', 'paper_log_width', 'paper_log_height']
