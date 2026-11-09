"""Offline residual box head; crop geometry is an explicit model input."""
import torch


class FocusBoxHead(torch.nn.Module):
    def __init__(self, mean, scale, width=64):
        super().__init__()
        self.register_buffer('mean', mean.reshape(1, -1))
        self.register_buffer('scale', scale.reshape(1, -1))
        self.hidden = torch.nn.Conv2d(mean.numel() + 4, width, 1)
        self.activation = torch.nn.ReLU()
        self.delta = torch.nn.Conv2d(width, 4, 1)
        torch.nn.init.zeros_(self.delta.weight)
        torch.nn.init.zeros_(self.delta.bias)

    def forward(self, spatial, proposal_geometry):
        features = (spatial - self.mean) / self.scale
        value = torch.cat([features, proposal_geometry], dim=1)[:, :, None, None]
        # Zero initialization preserves the input proposal exactly. The CPU
        # decodes center/log-size corrections using its integer crop geometry.
        return self.delta(self.activation(self.hidden(value))).flatten(1)


def normalized_boxes(encoded):
    center = encoded[:, :2]
    size = encoded[:, 2:].clamp(-8, 2).exp()
    return torch.cat([center - size / 2, center + size / 2], dim=1)
