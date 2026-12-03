#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""执行侧诊断：关节跟踪误差 / 状态分布偏移 / 图像通道。"""
from __future__ import annotations

import json
import os
import sys

os.environ.setdefault("MUJOCO_GL", "egl")

import numpy as np  # noqa: E402
import torch  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = HERE
while not os.path.isdir(os.path.join(PROJECT, 'scenes')):
    PROJECT = os.path.dirname(PROJECT)
sys.path.insert(0, PROJECT)

from envs.grasp_env import GraspEnv, TASK_TEXT, LIMITS_DEG, GRIPPER_MAX_M  # noqa: E402
from lerobot.policies.pi05 import PI05Policy  # noqa: E402
from lerobot.processor import PolicyProcessorPipeline  # noqa: E402

CKPT = "/tmp/ckpt_old"
D_OLD = os.path.expanduser("~/rjx/piper_x/pi0.5/checkpoints/1117-30")
KEYS = ("top", "left_wrist", "right_wrist")


def batch_of(obs):
    b = {}
    for k in KEYS:
        img = torch.tensor(obs["images"][k], dtype=torch.float32)
        b[f"observation.images.{k}"] = img.permute(2, 0, 1).unsqueeze(0) / 255.0
    b["observation.state"] = torch.tensor(obs["state"], dtype=torch.float32).unsqueeze(0)
    b["task"] = [TASK_TEXT]
    return b


policy = PI05Policy.from_pretrained(CKPT).eval()
pre = PolicyProcessorPipeline.from_pretrained(CKPT, config_filename="policy_preprocessor.json")
post = PolicyProcessorPipeline.from_pretrained(CKPT, config_filename="policy_postprocessor.json")
env = GraspEnv()
obs = env.reset()

# ---------- ③ 图像通道检查 ----------
img = obs["images"]["top"]
print("=== 图像通道 ===")
print(f"  形状 {img.shape} dtype {img.dtype}")
print(f"  左上角像素 RGB = {img[0,0]}")
print(f"  中心像素   RGB = {img[240,320]}")
print("  （MuJoCo 渲染是 RGB；若与真机图色调相反则说明通道错）")

# ---------- 训练集状态统计 ----------
stats = json.load(open(os.path.join(D_OLD, "meta", "stats.json")))
mean_tr = np.array(stats["observation.state"]["mean"])
std_tr = np.array(stats["observation.state"]["std"])
min_tr, max_tr = np.array(stats["observation.state"]["min"]), np.array(stats["observation.state"]["max"])

m, d = env.m, env.d
track_err, state_hist, cmd_hist = [], [], []
queue, steps = [], 0
for step in range(400):
    # 记录"指令 vs 实际"（上一步的 ctrl 与当前 qpos）
    if step > 0:
        err = []
        for arm, suf in ((0, "_R"), (7, "")):
            for j in range(6):
                jid = m.joint(f"joint{j+1}{suf}").id
                err.append(abs(d.qpos[m.jnt_qposadr[jid]] - d.ctrl[arm + j]))
        track_err.append(np.degrees(np.mean(err)))
    if not queue:
        b = pre(batch_of(obs))
        with torch.no_grad():
            out = policy.predict_action_chunk(b)
        acts = post({"action": out})["action"][0].float().cpu().numpy()
        queue = [np.clip(acts[i], -100, 100) for i in range(50)]
    obs, info = env.step(queue.pop(0))
    state_hist.append(obs["state"])
    steps += 1

state_hist = np.array(state_hist)
print("\n=== ② 状态分布（仿真 vs 训练集）===")
print(f"{'维度':>4}{'仿真 min':>10}{'仿真 max':>10}{'训练 min':>10}{'训练 max':>10}{'越界%':>8}")
for j in range(14):
    lo, hi = min_tr[j], max_tr[j]
    out_frac = 100 * np.mean((state_hist[:, j] < lo) | (state_hist[:, j] > hi))
    print(f"{j:>4}{state_hist[:,j].min():>10.1f}{state_hist[:,j].max():>10.1f}"
          f"{lo:>10.1f}{hi:>10.1f}{out_frac:>8.0f}")

print(f"\n=== ① 关节跟踪误差（指令 vs 实际）===")
print(f"  平均 {np.mean(track_err):.2f}°   中位 {np.median(track_err):.2f}°   "
      f"最大 {np.max(track_err):.2f}°")
print(f"  >5° 的步数占比 {100*np.mean(np.array(track_err) > 5):.0f}%")
env.close()
