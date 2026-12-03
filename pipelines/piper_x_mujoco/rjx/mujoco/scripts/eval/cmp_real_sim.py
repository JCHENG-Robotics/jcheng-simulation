#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""对照实验：同一状态，分别喂【真机图像】和【仿真图像】，比较策略输出的动作。

用法: MUJOCO_GL=egl python scripts/cmp_real_sim.py --frame 0
"""
from __future__ import annotations

import argparse
import glob
import os
import sys

os.environ.setdefault("MUJOCO_GL", "egl")

import av
import numpy as np  # noqa: E402
import pyarrow.parquet as pq  # noqa: E402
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


def real_frame(frame: int):
    """从旧数据集取指定帧的三路图像 + 状态"""
    st = np.load("/tmp/states.npy")
    imgs = {}
    for k in KEYS:
        v = sorted(glob.glob(f"{D_OLD}/videos/observation.images.{k}/chunk-*/*.mp4"))[0]
        c = av.open(v)
        s = c.streams.video[0]
        got = None
        for i, f in enumerate(c.decode(s)):
            if i == frame:
                got = f.to_ndarray(format="rgb24")
                break
        c.close()
        imgs[k] = got
    return imgs, st[frame]


def sim_frame(state14):
    env = GraspEnv()
    env.reset()
    d, m = env.d, env.m
    for i, (lo, hi) in enumerate(LIMITS_DEG):
        d.qpos[m.jnt_qposadr[m.joint(f"joint{i+1}").id]] = np.radians(
            lo + (state14[7 + i] + 100.0) / 200.0 * (hi - lo))
        d.qpos[m.jnt_qposadr[m.joint(f"joint{i+1}_R").id]] = np.radians(
            lo + (state14[i] + 100.0) / 200.0 * (hi - lo))
    g = state14[6] / 100.0 * GRIPPER_MAX_M
    gr = state14[13] / 100.0 * GRIPPER_MAX_M
    d.qpos[m.jnt_qposadr[m.joint("gripper").id]] = gr
    d.qpos[m.jnt_qposadr[m.joint("gripper_joint1").id]] = 0.5 * gr
    d.qpos[m.jnt_qposadr[m.joint("gripper_joint2").id]] = -0.5 * gr
    d.qpos[m.jnt_qposadr[m.joint("gripper_R").id]] = g
    d.qpos[m.jnt_qposadr[m.joint("gripper_joint1_R").id]] = 0.5 * g
    d.qpos[m.jnt_qposadr[m.joint("gripper_joint2_R").id]] = -0.5 * g
    import mujoco
    mujoco.mj_forward(m, d)
    return env.observe()["images"]


def run(policy, pre, post, imgs, state14):
    b = {}
    for k in KEYS:
        img = torch.tensor(np.asarray(imgs[k]), dtype=torch.float32)
        b[f"observation.images.{k}"] = img.permute(2, 0, 1).unsqueeze(0) / 255.0
    b["observation.state"] = torch.tensor(state14, dtype=torch.float32).unsqueeze(0)
    b["task"] = [TASK_TEXT]
    with torch.no_grad():
        out = policy.predict_action_chunk(pre(b))
    return post({"action": out})["action"][0].float().cpu().numpy()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--frame", type=int, default=0)
    args = ap.parse_args()

    policy = PI05Policy.from_pretrained(CKPT).eval()
    pre = PolicyProcessorPipeline.from_pretrained(CKPT, config_filename="policy_preprocessor.json")
    post = PolicyProcessorPipeline.from_pretrained(CKPT, config_filename="policy_postprocessor.json")

    real_imgs, state14 = real_frame(args.frame)
    print(f"状态: {np.round(state14,1)}")

    a_real = run(policy, pre, post, real_imgs, state14)
    print(f"\n【真机图像】前 3 步动作（前 7 维）:")
    for i in range(3):
        print("  ", np.round(a_real[i][:7], 1))

    sim_imgs = sim_frame(state14)
    a_sim = run(policy, pre, post, sim_imgs, state14)
    print(f"\n【仿真图像】前 3 步动作（前 7 维）:")
    for i in range(3):
        print("  ", np.round(a_sim[i][:7], 1))

    s0 = state14[:7]
    print(f"\n相对当前状态的最大变化量（前 7 维，绝对值, 取前 10 步）:")
    print(f"  真机图像: {np.abs(a_real[:10] - s0).max(axis=0).round(1)}")
    print(f"  仿真图像: {np.abs(a_sim[:10] - s0).max(axis=0).round(1)}")
    print(f"\n动作幅度（前 10 步相对状态的平均绝对变化）:")
    print(f"  真机图像: {np.abs(a_real[:10] - s0).mean():.2f}")
    print(f"  仿真图像: {np.abs(a_sim[:10] - s0).mean():.2f}")


if __name__ == "__main__":
    main()
