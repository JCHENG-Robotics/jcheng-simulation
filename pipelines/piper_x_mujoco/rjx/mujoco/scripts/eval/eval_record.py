#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""零样本评测 + 录制第一个 episode 的视频。

用法:
    MUJOCO_GL=egl python scripts/eval_record.py --episodes 5 --max-steps 400
"""
from __future__ import annotations

import argparse
import os
import sys
import time

os.environ.setdefault("MUJOCO_GL", "egl")

import cv2  # noqa: E402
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
    ap.add_argument("--out", default="/tmp/posecheck/zero_shot.mp4")
    args = ap.parse_args()

    policy = PI05Policy.from_pretrained(args.ckpt).eval()
    pre = PolicyProcessorPipeline.from_pretrained(args.ckpt, config_filename="policy_preprocessor.json")
    post = PolicyProcessorPipeline.from_pretrained(args.ckpt, config_filename="policy_postprocessor.json")

    env = GraspEnv()
    env.reset()
    print(f"物块初始 z = {env.obj_z0*1000:.1f} mm")
    print(f"{'ep':>3}{'步数':>6}{'最大抬升(mm)':>14}{'成功':>6}{'耗时s':>8}")

    writer = None
    ok_list = []
    for ep in range(args.episodes):
        t0 = time.perf_counter()
        obs = env.reset()
        queue, max_lift, info = [], -1.0, {"obj_lift": 0.0, "success": False}
        steps = 0
        if ep == 0:
            writer = cv2.VideoWriter(args.out, cv2.VideoWriter_fourcc(*"mp4v"),
                                     30, (env.w, env.h))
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
            if ep == 0:
                writer.write(cv2.cvtColor(obs["images"]["top"], cv2.COLOR_RGB2BGR))
            if info["success"]:
                break
        if writer is not None:
            writer.release()
            writer = None
        ok = max_lift > 0.05
        ok_list.append(ok)
        print(f"{ep:>3}{steps:>6}{max_lift*1000:>14.1f}{'✅' if ok else '❌':>6}"
              f"{time.perf_counter()-t0:>8.1f}")

    env.close()
    print(f"\n成功率: {sum(ok_list)}/{len(ok_list)} = {100*sum(ok_list)/len(ok_list):.0f}%")
    print(f"视频: {args.out}")


if __name__ == "__main__":
    main()
