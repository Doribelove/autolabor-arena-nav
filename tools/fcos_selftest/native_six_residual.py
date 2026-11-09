"""Small six-logit residual classifier; Conv/ReLU/Add deployment structure."""
import copy

import torch


class SixResidualHead(torch.nn.Module):
    def __init__(self, linear_weight, linear_bias, mean, scale, width=96):
        super().__init__()
        self.linear = torch.nn.Conv2d(384, 6, 1)
        with torch.no_grad():
            self.linear.weight.copy_(linear_weight)
            self.linear.bias.copy_(linear_bias)
        for value in self.linear.parameters():
            value.requires_grad_(False)
        self.hidden = torch.nn.Conv2d(384, width, 1)
        self.delta = torch.nn.Conv2d(width, 6, 1)
        torch.nn.init.zeros_(self.delta.weight)
        torch.nn.init.zeros_(self.delta.bias)
        self.register_buffer('feature_mean', mean.reshape(1, 384, 1, 1).clone())
        self.register_buffer('feature_scale', scale.reshape(1, 384, 1, 1).clone())
        self.normalization_folded = False

    def forward(self, features):
        if features.ndim == 2:
            features = features[:, :, None, None]
        normalized = features if self.normalization_folded else (features - self.feature_mean) / self.feature_scale
        return self.linear(features) + self.delta(torch.relu(self.hidden(normalized)))

    def fold_for_export(self):
        result = copy.deepcopy(self)
        if not result.normalization_folded:
            with torch.no_grad():
                result.hidden.weight.div_(result.feature_scale.reshape(1, 384, 1, 1))
                result.hidden.bias.sub_((result.hidden.weight * result.feature_mean).sum((1, 2, 3)))
            result.normalization_folded = True
        return result
