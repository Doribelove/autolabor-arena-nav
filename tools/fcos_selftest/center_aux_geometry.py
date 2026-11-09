"""Training-only geometry objective; inference tensors/decoder stay unchanged."""
from pathlib import Path

import torch

from native_float import load_modules
from train_native import ROOT


class CenterGIoULoss:
    def __init__(self, weight=2.):
        load_modules(ROOT / 'runtime/fcos_selftest_20261107/Heal-main')
        from heal.models.losses.giou_loss import GIoULoss
        self.loss = GIoULoss(loss_name='box_giou', loss_weight=weight)

    @staticmethod
    def boxes(outputs, target):
        _, offset, log_size = outputs
        batch, _, height, width = offset.shape
        mask = target['regression']
        if not mask.any():
            return None, None
        def selected(value):
            return value.reshape(batch, 2, 2, height, width).permute(0, 1, 3, 4, 2)[mask]
        predicted_center = selected(offset)
        predicted_size = selected(log_size).clamp(-8, 8).exp()
        actual_center = selected(target['offset'])
        actual_size = selected(target['log_size']).exp()
        # Both boxes share the same assigned cell origin. Translation cancels
        # in GIoU, so cell-relative coordinates preserve the exact box overlap.
        predicted = torch.cat([predicted_center - predicted_size / 2,
            predicted_center + predicted_size / 2], dim=1)
        actual = torch.cat([actual_center - actual_size / 2,
            actual_center + actual_size / 2], dim=1)
        return predicted, actual

    def __call__(self, outputs, target):
        predicted, actual = self.boxes(outputs, target)
        if predicted is None:
            return outputs[1].sum() * 0. + outputs[2].sum() * 0.
        return self.loss(predicted, actual)['box_giou']
