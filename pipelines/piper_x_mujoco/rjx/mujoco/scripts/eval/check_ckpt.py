#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""验证检查点能否完整加载（含键名重写）。"""
import os
import re
import sys

import torch
from safetensors.torch import load_file

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = HERE
while not os.path.isdir(os.path.join(PROJECT, 'scenes')):
    PROJECT = os.path.dirname(PROJECT)
sys.path.insert(0, PROJECT)

from lerobot.policies.pi05 import PI05Policy  # noqa: E402

CKPT = sys.argv[1] if len(sys.argv) > 1 else "/home/ums-5090/rjx/piper_x/pi0.5/eval_ckpt"

print(f"加载 {CKPT}")
pol = PI05Policy.from_pretrained(CKPT)
print("from_pretrained 完成")

sd = load_file(os.path.join(CKPT, "model.safetensors"))
print(f"检查点键数 {len(sd)}")
sample = [k for k in sd if "vision_tower" in k][:3]
print("检查点样例:", sample)

# 键名重写：vision_tower.encoder -> vision_tower.vision_model.encoder
sd2 = {re.sub(r"vision_tower\.(encoder|embeddings)\.",
              r"vision_tower.vision_model.\1.", k): v for k, v in sd.items()}
n_fix = sum(1 for a, b in zip(sd, sd2) if a != b)
print(f"重写键数 {n_fix}")

missing, unexpected = pol.load_state_dict(sd2, strict=False)
m_nonvis = [k for k in missing if "vision_tower" not in k]
u_nonvis = [k for k in unexpected if "vision_tower" not in k]
print("\n缺失:", list(missing));
print("多余:", list(unexpected))
print(f"\n缺失 {len(missing)} 个（其中非视觉塔 {len(m_nonvis)}）")
print(f"多余 {len(unexpected)} 个（其中非视觉塔 {len(u_nonvis)}）")
if m_nonvis:
    print("  非视觉塔缺失样例:", m_nonvis[:5])
if u_nonvis:
    print("  非视觉塔多余样例:", u_nonvis[:5])
