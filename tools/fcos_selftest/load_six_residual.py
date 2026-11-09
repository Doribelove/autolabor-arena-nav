"""Load the saved folded full ROI network without repeating normalization."""
from pathlib import Path

import torch

from native_refiner import build_refiner
from native_six_residual import SixResidualHead
from train_native import ROOT


def load_folded_refiner(path):
    saved = torch.load(str(path), map_location='cpu')
    if saved['model_kind'] != 'six_residual_roi_classifier' or not saved['normalization_folded']:
        raise ValueError('Expected the actually exported folded six-way full model')
    state = saved['state_dict']
    head = SixResidualHead(state['classifier.linear.weight'], state['classifier.linear.bias'],
        state['classifier.feature_mean'].flatten(), state['classifier.feature_scale'].flatten(), width=saved['width'])
    head.normalization_folded = True
    model = build_refiner(ROOT / 'runtime/fcos_selftest_20261107/Heal-main')
    model.classifier = head
    model.load_state_dict(state, strict=True)
    return model, saved
