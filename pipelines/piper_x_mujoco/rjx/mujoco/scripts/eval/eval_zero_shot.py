#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""零样本评测：用真机 SFT 权重在仿真里闭环跑 N 个 episode，统计成功率。

用法:
    MUJOCO_GL=egl python scripts/eval_zero_shot.py --episodes 5 --max-steps 400
"""
from __future__ import annotations

import argparse
import os
import sys
import time

os.environ.setdefault("MUJOCO_GL", "egl")

import numpy as np  # noqa: E402
import torch  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = HERE
while not os.path.isdir(os.path.join(PROJECT, 'scenes')):
    PROJECT = os.path.dirname(PROJECT)
sys.path.insert(0, PROJECT)

from envs.grasp_env import GraspEnv, TASK_TEXT  # noqa: E402
from lerobot.policies.pi05 import PI05Policy  # noqa: E402
from lerobot.processor import PolicyProcessorPipeline  # noqa: E402

CKPT = "/tmp/ckpt_pi05"
IMG_KEYS = ("top", "left_wrist", "right_wrist")


def obs_to_batch(obs):
    b = {}
    for k in IMG_KEYS:
        img = torch.tensor(obs["images"][k], dtype=torch.float32)
        b[f"observation.images.{k}"] = img.permute(2, 0, 1).unsqueeze(0) / 255.0
    b["observation.state"] = torch.tensor(obs["state"], dtype=torch.float32).unsqueeze(0)
    b["task"] = [TASK_TEXT]
    return b


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--episodes", type=int, default=5)
    ap.add_argument("--max-steps", type=int, default=400)
    ap.add_argument("--chunk", type=int, default=50)
    ap.add_argument("--ckpt", default=CKPT)
    args = ap.parse_args()

    policy = PI05Policy.from_pretrained(args.ckpt).eval()
    pre = PolicyProcessorPipeline.from_pretrained(args.ckpt, config_filename="policy_preprocessor.json")
    post = PolicyProcessorPipeline.from_pretrained(args.ckpt, config_filename="policy_postprocessor.json")

    env = GraspEnv()
    print(f"物块初始 z = {env.obj_z0*1000:.1f} mm")
    print(f"{'ep':>3}{'步数':>6}{'最大抬升(mm)':>14}{'最终抬升(mm)':>14}{'成功':>6}{'耗时s':>8}")


    results = []
    t_all = time.perf_counter()
    for ep in range(args.episodes):
        t0 = time.perf_counter()
        obs = env.reset()
        queue = []
        max_lift = -1.0
        info = {"obj_lift": 0.0}
        steps = 0
        for step in range(args.max_steps):
            if not queue:
                b = pre(obs_to_batch(obs))
                with torch.no_grad():
                    out = policy.predict_action_chunk(b)
                act = post({"action": out})["action"]
                acts = act[0].float().cpu().numpy()
                queue = [np.clip(acts[i], -100, 100) for i in range(min(args.chunk, len(acts)))]
            a = queue.pop(0)
            obs, info = env.step(a)
            steps += 1
            max_lift = max(max_lift, info["obj_lift"])
            if info["success"]:
                break
        ok = max_lift > 0.05
        results.append(ok)
        print(f"{ep:>3}{steps:>6}{max_lift*1000:>14.1f}{info['obj_lift']*1000:>14.1f}"
              f"{'✅' if ok else '❌':>6}{time.perf_counter()-t0:>8.1f}")

    env.close()
    print(f"\n成功率: {sum(results)}/{len(results)} = {100*sum(results)/len(results):.0f}%")
    print(f"总耗时 {time.perf_counter()-t_all:.1f} s")


if __name__ == "__main__":
    main()
