#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""零样本诊断：打印夹爪实际运动轨迹、物块位置、模型输出。"""
from __future__ import annotations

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

from envs.grasp_env import GraspEnv, TASK_TEXT  # noqa: E402
from lerobot.policies.pi05 import PI05Policy  # noqa: E402
from lerobot.processor import PolicyProcessorPipeline  # noqa: E402

CKPT = "/tmp/ckpt_pi05"
IMG_KEYS = ("top", "left_wrist", "right_wrist")


def batch_of(obs):
    b = {}
    for k in IMG_KEYS:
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

obj = env.d.xpos[env.obj_body].copy()
tip_nosuf = 0.5 * (env.d.xpos[env.m.body("gripper_link1").id] + env.d.xpos[env.m.body("gripper_link2").id])
tip_R = 0.5 * (env.d.xpos[env.m.body("gripper_link1_R").id] + env.d.xpos[env.m.body("gripper_link2_R").id])
print(f"物块位置      : {np.round(obj*1000, 1)} mm")
print(f"无后缀臂指尖  : {np.round(tip_nosuf*1000, 1)} mm  距物块 {np.linalg.norm(tip_nosuf-obj)*1000:.1f} mm")
print(f"_R 臂指尖     : {np.round(tip_R*1000, 1)} mm  距物块 {np.linalg.norm(tip_R-obj)*1000:.1f} mm")
print(f"初始状态(14维): {np.round(obs['state'],1)}")

queue = []
print(f"\n{'步':>4}{'动作前7维':>44}{'无后缀指尖距物块':>18}{'_R指尖距物块':>14}")
for step in range(200):
    if not queue:
        b = pre(batch_of(obs))
        with torch.no_grad():
            out = policy.predict_action_chunk(b)
        acts = post({"action": out})["action"][0].float().cpu().numpy()
        queue = [np.clip(acts[i], -100, 100) for i in range(50)]
        if step < 100:
            print(f"{step:>4}  " + np.array2string(queue[0][:7], precision=1, max_line_width=200))
    a = queue.pop(0)
    obs, info = env.step(a)
    if step % 20 == 0:
        tip1 = 0.5 * (env.d.xpos[env.m.body("gripper_link1").id] + env.d.xpos[env.m.body("gripper_link2").id])
        tip2 = 0.5 * (env.d.xpos[env.m.body("gripper_link1_R").id] + env.d.xpos[env.m.body("gripper_link2_R").id])
        print(f"{step:>4}  {'':44}{np.linalg.norm(tip1-obj)*1000:>16.1f} mm"
              f"{np.linalg.norm(tip2-obj)*1000:>12.1f} mm")
env.close()
