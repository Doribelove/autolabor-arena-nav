"""Training-only six-class CE at existing known matched-positive FCOS points."""
import torch
from torch.nn import functional as F

from native_float import supervised_loss as original_loss


class CapturedTarget:
    def __init__(self, target):
        self.target = target
        self.logits = self.labels = self.positive = None

    def __getattr__(self, name):
        return getattr(self.target, name)

    def __call__(self, *args, **kwargs):
        cls, reg, center = self.target(*args, **kwargs)
        self.logits, self.labels = cls['pred'], cls['target']
        self.positive = ((self.labels >= 0) & (self.labels < 6) & (cls['weight'] > 0)).detach()
        return cls, reg, center


class PositiveCompetitionLoss:
    def __init__(self, weight=.5):
        if weight < 0:
            raise ValueError('Nonnegative criterion weight required')
        self.weight = weight
        self.last_target = None
        self.last_stats = None

    def __call__(self, predictions, labels, supervision, modules, **kwargs):
        captured = CapturedTarget(modules[0])
        losses = original_loss(predictions, labels, supervision, (captured, *modules[1:]), **kwargs)
        if captured.positive.any():
            extra = F.cross_entropy(captured.logits[captured.positive], captured.labels[captured.positive].long())
            correct = (captured.logits[captured.positive].argmax(1) == captured.labels[captured.positive]).float().mean()
        else:
            extra = captured.logits.sum() * 0.
            correct = extra.detach()
        self.last_target = captured
        self.last_stats = dict(known_matched_positive_points=int(captured.positive.sum()),
            positive_six_way_ce=float(extra.detach()), positive_argmax_accuracy=float(correct.detach()), weight=self.weight)
        return dict(losses, positive_competition=extra * self.weight)
