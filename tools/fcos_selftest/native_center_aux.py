"""Small-target center/offset head around frozen original six-class FCOS."""
import math

import numpy as np
import torch
from torch import nn
from torch.nn import functional as F


class CenterAuxHead(nn.Module):
    def __init__(self):
        super().__init__()
        self.low_projection = nn.Conv2d(32, 32, 1)
        self.high_projection = nn.Conv2d(120, 32, 1)
        self.mix = nn.Sequential(nn.Conv2d(32, 32, 3, padding=1, groups=32), nn.ReLU(),
            nn.Conv2d(32, 32, 1), nn.ReLU(), nn.Conv2d(32, 32, 3, padding=1, groups=32), nn.ReLU(),
            nn.Conv2d(32, 32, 1), nn.ReLU())
        self.heatmap = nn.Conv2d(32, 2, 3, padding=1)
        self.offset = nn.Conv2d(32, 4, 3, padding=1)
        self.log_size = nn.Conv2d(32, 4, 3, padding=1)
        nn.init.normal_(self.heatmap.weight, std=.01)
        nn.init.constant_(self.heatmap.bias, -math.log(99.))
        nn.init.zeros_(self.offset.weight)
        nn.init.zeros_(self.offset.bias)
        nn.init.zeros_(self.log_size.weight)
        nn.init.constant_(self.log_size.bias, math.log(8.))

    def forward(self, low, high):
        value = F.relu(self.low_projection(low) + F.interpolate(self.high_projection(high), scale_factor=2., mode='nearest'))
        value = self.mix(value)
        return self.heatmap(value), self.offset(value), self.log_size(value)


class FrozenFcosCenterAux(nn.Module):
    def __init__(self, base):
        super().__init__()
        self.base = base
        for parameter in self.base.parameters():
            parameter.requires_grad_(False)
        self.base.eval()
        self.auxiliary = CenterAuxHead()

    def train(self, mode=True):
        super().train(mode)
        self.base.eval()
        return self

    def features(self, images):
        with torch.no_grad():
            features = self.base.backbone(images)
            pyramid = self.base.neck(features)
        return features[1], pyramid[0]

    def forward(self, images):
        return self.auxiliary(*self.features(images))

    def full_forward(self, images):
        # This path is used for inference/export. The original five-level head
        # keeps all its levels and normalization, including P7.
        features = self.base.backbone(images)
        pyramid = self.base.neck(features)
        original = self.base.head(pyramid)
        auxiliary = self.auxiliary(features[1], pyramid[0])
        return tuple(value for group in original for value in group) + tuple(auxiliary)


class CombinedExport(nn.Module):
    def __init__(self, model):
        super().__init__()
        self.model = model

    def forward(self, images):
        return self.model.full_forward(images)


def make_targets(boxes, classes, supervised, size, valid_size=None, stride=4, maximum_object_side=160.):
    """Nearest center assignment, with explicit unknown-class/large-object masks.

    The main FCOS still handles the full object-size range. This auxiliary
    target covers small focus objects; source detection annotations are intact.
    """
    cells = size // stride
    heatmap = np.zeros((2, cells, cells), np.float32)
    known = np.zeros_like(heatmap)
    known[:] = np.asarray(supervised, np.float32)[:2, None, None]
    offset = np.zeros((4, cells, cells), np.float32)
    log_size = np.zeros_like(offset)
    regression = np.zeros((2, cells, cells), np.bool_)
    owner_area = np.full((2, cells, cells), np.inf, np.float32)
    collisions, tiny_centers = 0, 0
    boxes = np.asarray(boxes, np.float32).reshape(-1, 4)
    classes = np.asarray(classes, np.int64).reshape(-1)
    if len(classes) != len(boxes):
        raise ValueError('Object/class count mismatch')
    # Known annotated object centers are valid competing-class negatives even
    # when the surrounding source leaves a focus class unannotated.
    for box in boxes:
        cx, cy = (box[:2] + box[2:]) / 2
        ix, iy = int(np.clip(math.floor(cx / stride), 0, cells - 1)), int(np.clip(math.floor(cy / stride), 0, cells - 1))
        known[:, max(0, iy - 1):min(cells, iy + 2), max(0, ix - 1):min(cells, ix + 2)] = 1.
    # A large focus object is unknown to this size-specialized branch, not a
    # false background example. It remains a positive for the original FCOS.
    for box, category in zip(boxes, classes):
        if category not in [0, 1] or max(box[2:] - box[:2]) <= maximum_object_side:
            continue
        x, y = np.floor(box[:2] / stride).astype(int)
        right, bottom = np.ceil(box[2:] / stride).astype(int)
        known[category, max(0, y - 1):min(cells, bottom + 1), max(0, x - 1):min(cells, right + 1)] = 0.
    for box, category in zip(boxes, classes):
        width, height = box[2:] - box[:2]
        if category not in [0, 1] or min(width, height) <= 0 or max(width, height) > maximum_object_side:
            continue
        cx, cy = (box[:2] + box[2:]) / 2
        ix, iy = int(np.clip(math.floor(cx / stride), 0, cells - 1)), int(np.clip(math.floor(cy / stride), 0, cells - 1))
        radius = min(4, max(0, int(min(width, height) / stride / 6)))
        axis = np.arange(-radius, radius + 1, dtype=np.float32)
        yy, xx = np.meshgrid(axis, axis, indexing='ij')
        sigma = (2 * radius + 1) / 6.
        gaussian = np.exp(-(xx * xx + yy * yy) / (2 * sigma * sigma))
        left, right = min(ix, radius), min(cells - ix - 1, radius)
        top, bottom = min(iy, radius), min(cells - iy - 1, radius)
        y_slice, x_slice = slice(iy - top, iy + bottom + 1), slice(ix - left, ix + right + 1)
        np.maximum(heatmap[category, y_slice, x_slice],
            gaussian[radius - top:radius + bottom + 1, radius - left:radius + right + 1],
            out=heatmap[category, y_slice, x_slice])
        known[category, y_slice, x_slice] = 1.
        if regression[category, iy, ix]:
            collisions += 1
        if width * height >= owner_area[category, iy, ix]:
            continue
        owner_area[category, iy, ix] = width * height
        regression[category, iy, ix] = True
        first = category * 2
        offset[first:first + 2, iy, ix] = [cx / stride - (ix + .5), cy / stride - (iy + .5)]
        log_size[first:first + 2, iy, ix] = np.log([width / stride, height / stride])
        tiny_centers += int(min(width, height) < stride)
    if valid_size is not None:
        width, height = valid_size
        known[:, math.ceil(height / stride):, :] = 0.
        known[:, :, math.ceil(width / stride):] = 0.
    return dict(heatmap=torch.from_numpy(heatmap), known=torch.from_numpy(known),
        offset=torch.from_numpy(offset), log_size=torch.from_numpy(log_size), regression=torch.from_numpy(regression),
        collisions=collisions, tiny_centers=tiny_centers)


def auxiliary_loss(outputs, target):
    heatmap, offset, log_size = outputs
    probability = heatmap.sigmoid().clamp(1e-4, 1 - 1e-4)
    actual = target['heatmap']
    positive = actual.eq(1)
    negative = actual.lt(1)
    count = (positive * target['known']).sum().clamp_min(1.)
    positive_loss = -(probability.log() * (1 - probability).square() * positive * target['known']).sum()
    negative_loss = -((1 - probability).log() * probability.square() * (1 - actual).pow(4) * negative * target['known']).sum()
    mask = target['regression'].unsqueeze(2).expand(-1, -1, 2, -1, -1).reshape_as(offset)
    if mask.any():
        loss_offset = F.smooth_l1_loss(offset[mask], target['offset'][mask])
        loss_size = F.smooth_l1_loss(log_size[mask], target['log_size'][mask])
    else:
        loss_offset, loss_size = offset.sum() * 0., log_size.sum() * 0.
    return dict(heatmap=(positive_loss + negative_loss) / count,
                offset=loss_offset, log_size=.2 * loss_size)


def target_batch(values, device):
    return {name: torch.stack([row[name] for row in values]).to(device)
            for name in ['heatmap', 'known', 'offset', 'log_size', 'regression']}


def decode_auxiliary(outputs, scale, valid_size, original_size, stride=4, minimum_score=.05,
                     maximum_object_side=160., maximum=100):
    """Decode real auxiliary output only; no GT access or category override."""
    heatmap, offset, log_size = [value.detach() if isinstance(value, torch.Tensor) else torch.from_numpy(value) for value in outputs]
    if heatmap.ndim == 3:
        heatmap, offset, log_size = heatmap[None], offset[None], log_size[None]
    if heatmap.shape[0] != 1 or heatmap.shape[1] != 2 or offset.shape[1] != 4 or log_size.shape != offset.shape:
        raise ValueError('Expected one actual2class center/4offset/4size tensor group')
    if not all(torch.isfinite(value).all() for value in [heatmap, offset, log_size]):
        raise ValueError('Nonfinite actual auxiliary outputs')
    probability = heatmap.sigmoid()
    peaks = probability * probability.eq(F.max_pool2d(probability, kernel_size=3, stride=1, padding=1))
    scores, indices = peaks.flatten().topk(min(maximum, peaks.numel()))
    cells_h, cells_w = probability.shape[-2:]
    valid_width, valid_height = valid_size
    source_width, source_height = original_size
    sx, sy = scale
    result = []
    for score, index in zip(scores.cpu().tolist(), indices.cpu().tolist()):
        if score < minimum_score:
            continue
        category, point = divmod(index, cells_h * cells_w)
        iy, ix = divmod(point, cells_w)
        first = category * 2
        dx, dy = offset[0, first:first + 2, iy, ix].cpu().tolist()
        width, height = torch.exp(log_size[0, first:first + 2, iy, ix].clamp(-8, 8)).cpu().tolist()
        width, height = width * stride, height * stride
        cx, cy = (ix + .5 + dx) * stride, (iy + .5 + dy) * stride
        if not (0 <= cx < valid_width and 0 <= cy < valid_height) or max(width, height) > maximum_object_side:
            continue
        box = np.clip([(cx - width / 2) / sx, (cy - height / 2) / sy,
            (cx + width / 2) / sx, (cy + height / 2) / sy], [0, 0, 0, 0], [source_width, source_height] * 2)
        if box[2] <= box[0] or box[3] <= box[1]:
            continue
        result.append(dict(class_id=category, confidence=score, bbox_original=box.tolist(),
            detection_source='frozen_fcos_center_aux'))
    return result
