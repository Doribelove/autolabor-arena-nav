"""Experimental constant center pooling; original global refiner stays intact."""
import torch

from native_refiner import build_refiner


def pooled_features(features, width):
    if width not in [1, 3, 5, 7]:
        raise ValueError('Expected a fixed center window1/3/5/7')
    start = (7 - width) // 2
    return torch.nn.functional.adaptive_avg_pool2d(features[:, :, start:start + width, start:start + width], 1)


class PoolRefiner(torch.nn.Module):
    def __init__(self, base, width):
        super().__init__()
        if width not in [1, 3, 5, 7]:
            raise ValueError('Unsupported constant pooling window')
        self.backbone = base.backbone
        self.classifier = base.classifier
        self.width = width

    def forward(self, images):
        features = self.backbone(images)[-1]
        return self.classifier(pooled_features(features, self.width)).flatten(1)


def build_pool_refiner(source, width, pretrained=None):
    return PoolRefiner(build_refiner(source, pretrained), width)
