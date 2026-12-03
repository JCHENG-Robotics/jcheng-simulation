#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""闭环跑一次 pi05 策略（M3：第一次让仿真机械臂真的动起来）。

用法:
    MUJOCO_GL=egl python scripts/run_policy.py --max-steps 300 --chunk 50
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


def obs_to_batch(obs, task=TASK_TEXT):
    files = {"top": "observation.images.top",
             "left_wrist": "observation.images.left_wrist",
             "right_wrist": "observation.images.right_wrist"}
    batch = {}
    for key, name in files.items():
        img = torch.tensor(obs["images"][key], dtype=torch.float32)
        batch[name] = img.permute(2, 0, 1).unsqueeze(0) / 255.0
    batch["observation.state"] = torch.tensor(obs["state"], dtype=torch.float32).unsqueeze(0)
    batch["task"] = [task]
    return batch


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--max-steps", type=int, default=300)
    ap.add_argument("--chunk", type=int, default=50, help="每次推理执行多少步")
    ap.add_argument("--ckpt", default=CKPT)
    ap.add_argument("--save-every", type=int, default=50)
    ap.add_argument("--outdir", default="/tmp/m3_frames")
    args = ap.parse_args()

    os.makedirs(args.outdir, exist_ok=True)

    print("加载策略...")
    policy = PI05Policy.from_pretrained(args.ckpt).eval()
    pre = PolicyProcessorPipeline.from_pretrained(args.ckpt, config_filename="policy_preprocessor.json")
    post = PolicyProcessorPipeline.from_pretrained(args.ckpt, config_filename="policy_postprocessor.json")

    print("创建环境...")
    env = GraspEnv()
    obs = env.reset()
    print(f"复位完成，物块高度 {env.obj_z0:.3f} m，关节(度) {np.round(obs['state'], 1)}")

    queue: list[np.ndarray] = []
    t_infer, n_infer = 0.0, 0
    success = False
    t0 = time.perf_counter()

    for step in range(args.max_steps):
        if not queue:
            b = pre(obs_to_batch(obs))
            ts = time.perf_counter()
            with torch.no_grad():
                out = policy.predict_action_chunk(b)
            act = post({"action": out})["action"]
            t_infer += time.perf_counter() - ts
            n_infer += 1
            acts = act[0].float().cpu().numpy()
            queue = [np.clip(acts[i], -100, 100) for i in range(min(args.chunk, len(acts)))]
            print(f"[step {step:3d}] 推理 #{n_infer}: 用时 {(time.perf_counter()-ts)*1000:.0f} ms, "
                  f"chunk 首步 {np.round(queue[0][:7], 1)}")

        a = queue.pop(0)
        obs, info = env.step(a)

        if step % 10 == 0:
            print(f"          step {step:3d}  lift={info['obj_lift']*1000:+6.1f} mm  "
                  f"obj_z={info['obj_pos'][2]:.3f}")
        if step % args.save_every == 0:
            import cv2
            cv2.imwrite(os.path.join(args.outdir, f"top_{step:03d}.png"),
                        cv2.cvtColor(obs["images"]["top"], cv2.COLOR_RGB2BGR))
        if info["success"]:
            success = True
            print(f"\n✅ 抬起超过 50 mm，step {step}")
            break

    wall = time.perf_counter() - t0
    print(f"\n完成: {args.max_steps if not success else step+1} 步, 用时 {wall:.1f} s")
    print(f"  推理 {n_infer} 次, 平均 {t_infer/max(1,n_infer)*1000:.0f} ms/次")
    print(f"  最终抬升: {info['obj_lift']*1000:+.1f} mm   成功: {success}")
    env.close()


if __name__ == "__main__":
    main()
