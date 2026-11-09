"""Six mutually exclusive object classes, using the existing exportable ROI net."""
import torch

from native_refiner import build_refiner


def build_six_refiner(source, pretrained=None):
    model = build_refiner(source, pretrained)
    model.classifier = torch.nn.Conv2d(384, 6, 1)
    return model
