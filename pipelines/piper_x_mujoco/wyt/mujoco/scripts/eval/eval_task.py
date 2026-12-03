#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""任务级评测：抓取 → 交接 → 放入篮子，分段统计。

判据
  抓取成功  : 物块抬升 > 50 mm 且保持 30 步以上
  放置成功  : 物块中心进入篮子内部（|dx|<0.10, |dy|<0.08, z<0.48）
  任务成功  : 放置成功（交接隐含在过程中，不单独判定）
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

IMG_KEYS = ("top", "left_wrist", "right_wrist")
BASKET = np.array([0.35, 0.25])
OBJ_XY = (float(os.environ.get("OBJ_X", "0.999")),
          float(os.environ.get("OBJ_Y", "-0.043")))
IN_BASKET_XY = np.array([0.10, 0.08])
IN_BASKET_Z = 0.48


def obs_to_batch(obs):
    b = {}
    for k in IMG_KEYS:
        img = torch.tensor(obs["images"][k], dtype=torch.float32)
        b[f"observation.images.{k}"] = img.permute(2, 0, 1).unsqueeze(0) / 255.0
    b["observation.state"] = torch.tensor(obs["state"], dtype=torch.float32).unsqueeze(0)
    b["task"] = [TASK_TEXT]
    return b




def load_remapped(ckpt):
    """加载检查点，并修正视觉塔的层级命名差异（不同 LeRobot 版本）。"""
    import re
    from safetensors.torch import load_file
    pol = PI05Policy.from_pretrained(ckpt)
    sd = load_file(os.path.join(ckpt, "model.safetensors"))
    pat = [(r"vision_tower\.encoder\.", "vision_tower.vision_model.encoder."),
           (r"vision_tower\.embeddings\.", "vision_tower.vision_model.embeddings."),
           (r"vision_tower\.post_layernorm\.", "vision_tower.vision_model.post_layernorm.")]
    for a, b in pat:
        sd = {re.sub(a, b, k): v for k, v in sd.items()}
    missing, unexpected = pol.load_state_dict(sd, strict=False)
    heavy = [k for k in missing if "vision_tower" not in k]
    print(f"[加载] 缺失 {len(missing)}（非视觉塔 {len(heavy)}）  多余 {len(unexpected)}")
    assert not heavy, f"关键权重缺失: {heavy[:3]}"
    return pol

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--episodes", type=int, default=20)
    ap.add_argument("--max-steps", type=int, default=800)
    ap.add_argument("--chunk", type=int, default=50)
    ap.add_argument("--seed", type=int, default=1000)
    ap.add_argument("--ckpt", default="/tmp/ckpt_old")
    ap.add_argument("--out", default="/tmp/posecheck/task_eval.mp4")
    args = ap.parse_args()

    policy = load_remapped(args.ckpt).eval()
    pre = PolicyProcessorPipeline.from_pretrained(args.ckpt, config_filename="policy_preprocessor.json")
    post = PolicyProcessorPipeline.from_pretrained(args.ckpt, config_filename="policy_postprocessor.json")
    env = GraspEnv()
    env.reset()

    print(f"{'ep':>3}{'步数':>6}{'峰值抬升':>10}{'抓取':>6}{'放置':>6}{'最终高度':>10}{'耗时':>7}")
    n_pick = n_place = 0
    writer = None
    for ep in range(args.episodes):
        t0 = time.perf_counter()
        torch.manual_seed(args.seed + ep)
        np.random.seed(args.seed + ep)
        obs = env.reset(obj_xy=OBJ_XY)
        queue, max_lift, hold = [], -1.0, 0
        picked = placed = False
        if ep == 0:
            writer = cv2.VideoWriter(args.out, cv2.VideoWriter_fourcc(*"mp4v"),
                                     30, (env.w, env.h))
        pos = env.d.xpos[env.obj_body]
        for step in range(args.max_steps):
            if not queue:
                b = pre(obs_to_batch(obs))
                with torch.no_grad():
                    out = policy.predict_action_chunk(b)
                acts = post({"action": out})["action"][0].float().cpu().numpy()
                queue = [np.clip(acts[i], -100, 100) for i in range(min(args.chunk, len(acts)))]
            obs, info = env.step(queue.pop(0))
            lift = info["obj_lift"]
            max_lift = max(max_lift, lift)
            hold = hold + 1 if lift > 0.05 else 0
            if hold >= 30:
                picked = True
            pos = env.d.xpos[env.obj_body]
            if (abs(pos[0] - BASKET[0]) < IN_BASKET_XY[0]
                    and abs(pos[1] - BASKET[1]) < IN_BASKET_XY[1]
                    and pos[2] < IN_BASKET_Z):
                placed = True
                break
            if ep == 0:
                writer.write(cv2.cvtColor(obs["images"]["top"], cv2.COLOR_RGB2BGR))
        if writer is not None:
            writer.release()
            writer = None
        n_pick += picked
        n_place += placed
        print(f"{ep:>3}{step+1:>6}{max_lift*1000:>10.0f}{'✅' if picked else '❌':>6}"
              f"{'✅' if placed else '❌':>6}{pos[2]*1000:>10.0f}"
              f"{time.perf_counter()-t0:>7.1f}")

    env.close()
    print(f"\n抓取成功 {n_pick}/{args.episodes}  "
          f"放置成功 {n_place}/{args.episodes}  "
          f"任务完成率 {100*n_place/args.episodes:.0f}%")


if __name__ == "__main__":
    main()
