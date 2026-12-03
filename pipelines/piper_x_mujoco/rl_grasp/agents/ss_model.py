# -*- coding: utf-8 -*-
"""SpatialSoftmax CNN 模型（对齐 mjlab 的 SpatialSoftmaxCNNModel）。

与 RSL-RL 自带 CNNModel 的区别:
    自带:    卷积 → Flatten → 28800 维
    本模型:  卷积 → SpatialSoftmax → 2×C 维 (关键点坐标)

mjlab 的配置:
    output_channels=[16,32], kernel_size=[5,3], stride=[2,2],
    spatial_softmax=True, spatial_softmax_temperature=1.0
"""
import torch
import torch.nn as nn
from rsl_rl.models import CNNModel


class SpatialSoftmaxEncoder(nn.Module):
    """卷积 + 空间 softmax，输出每个通道的期望坐标 (x, y)。"""

    def __init__(self, input_channels, input_dim=None, output_channels=(16, 32),
                 kernel_size=5, stride=2, activation="elu", temperature=1.0,
                 **kwargs):
        super().__init__()
        n = len(output_channels)
        ks = list(kernel_size) if isinstance(kernel_size, (list, tuple)) else [kernel_size] * n
        st = list(stride) if isinstance(stride, (list, tuple)) else [stride] * n
        act = {"elu": nn.ELU, "relu": nn.ReLU, "tanh": nn.Tanh,
               "gelu": nn.GELU}.get(str(activation).lower(), nn.ELU)

        layers, c = [], int(input_channels)
        for oc, k, s in zip(output_channels, ks, st):
            layers += [nn.Conv2d(c, int(oc), int(k), int(s)), act()]
            c = int(oc)
        self.conv = nn.Sequential(*layers)
        self.channels = c
        self.temperature = float(temperature)
        self._output_dim = 2 * c

    @property
    def output_channels(self):
        # 必须返回 None: RSL-RL 的 CNNModel 要求 CNN 输出已展平
        return None

    @property
    def output_dim(self):
        return self._output_dim

    def forward(self, x):
        f = self.conv(x)
        b, c, h, w = f.shape
        p = (f.reshape(b, c, -1) / self.temperature).softmax(dim=-1)
        ys = torch.linspace(-1.0, 1.0, h, device=x.device, dtype=p.dtype)
        xs = torch.linspace(-1.0, 1.0, w, device=x.device, dtype=p.dtype)
        gy, gx = torch.meshgrid(ys, xs, indexing="ij")
        ex = (p * gx.reshape(-1)).sum(-1)
        ey = (p * gy.reshape(-1)).sum(-1)
        return torch.cat([ex, ey], dim=-1)


class SpatialSoftmaxCNNModel(CNNModel):
    """CNNModel，但用 SpatialSoftmax 代替 flatten。"""

    def __init__(self, obs, obs_groups, obs_set, output_dim,
                 hidden_dims=(256, 128, 64), activation="elu",
                 obs_normalization=False, distribution_cfg=None,
                 cnn_cfg=None, cnns=None):
        if cnns is None:
            self._get_obs_dim(obs, obs_groups, obs_set)
            cfg = cnn_cfg or {}
            if not isinstance(cfg, dict) or not all(isinstance(v, dict) for v in cfg.values()):
                cfg = {g: cfg for g in self.obs_groups_2d}
            cnns = {}
            for i, g in enumerate(self.obs_groups_2d):
                kw = dict(cfg.get(g, {}))
                kw.pop("activation", None)          # 由上层统一传入
                kw.pop("input_dim", None)
                kw.pop("input_channels", None)
                cnns[g] = SpatialSoftmaxEncoder(
                    input_channels=self.obs_channels_2d[i],
                    input_dim=self.obs_dims_2d[i],
                    activation=activation,
                    **kw,
                )
        super().__init__(
            obs, obs_groups, obs_set, output_dim, hidden_dims, activation,
            obs_normalization, distribution_cfg, cnn_cfg=None, cnns=cnns,
        )
