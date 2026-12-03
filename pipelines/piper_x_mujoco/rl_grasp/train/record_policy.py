# -*- coding: utf-8 -*-
"""录制训练好的策略在执行抓取时的画面（左=主相机 / 右=侧视）。

用法: python train/record_policy.py --ckpt runs/rsl_v1/model_3000.pt --tag rsl_v1
"""
import argparse
import os
import sys

import cv2
import numpy as np
import torch

os.environ.setdefault("MUJOCO_GL", "egl")
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "config"))

import vision_config as V
import rsl_train_cfg as RC
from envs.vision_env import PiperVisionEnv
from envs.rsl_adapter import PiperVecEnv
from rsl_rl.runners import OnPolicyRunner

VW, VH, FPS = 600, 400, 25


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ckpt", type=str, default="")
    ap.add_argument("--tag", type=str, default="rsl_v1")
    ap.add_argument("--device", type=str, default="cuda")
    ap.add_argument("--episodes", type=int, default=2)
    ap.add_argument("--out", type=str, default="/tmp/policy_grasp.mp4")
    args = ap.parse_args()

    ckpt = args.ckpt
    if not ckpt:
        d = os.path.join(RC.RUNS, args.tag)
        cks = [f for f in os.listdir(d) if f.startswith("model_")]
        cks.sort(key=lambda s: int("".join(c for c in s if c.isdigit()) or 0))
        ckpt = os.path.join(d, cks[-1])
    print("加载:", ckpt)

    env = PiperVisionEnv(seed=2024)
    venv = PiperVecEnv([env], device=args.device)
    runner = OnPolicyRunner(venv, RC.TRAIN_CFG, log_dir=None, device=args.device)
    runner.load(ckpt, strict=True, map_location=args.device)
    policy = runner.alg.actor
    policy.eval()

    # 侧视相机
    import mujoco
    cam_side = mujoco.MjvCamera()
    cam_side.lookat[:] = [0.47, 0.0, 0.46]
    cam_side.distance = 0.6
    cam_side.azimuth = 145.0
    cam_side.elevation = -8.0
    ren = mujoco.Renderer(env.m, VH, VW)
    frames = []

    def snap():
        ren.update_scene(env.d, camera=env.cam_id)
        a = ren.render().copy()
        ren.update_scene(env.d, cam_side)
        b = ren.render().copy()
        frames.append(np.hstack([a, b]))

    for ep in range(args.episodes):
        obs_td = venv.get_observations()
        env.reset(seed=2024 + ep)
        venv._obs = venv._pack([env._obs()])
        obs_td = venv._obs
        done = False
        steps = 0
        lift_max = 0.0
        while not done and steps < 320:
            with torch.no_grad():
                try:
                    act = policy(obs_td, stochastic_output=False)
                except TypeError:
                    act = policy.act(obs_td, stochastic_output=False)
            a = act.detach().cpu().numpy()
            if a.ndim > 1:
                a = a[0]
            o, r, term, trunc, info = env.step(a)
            venv._obs = venv._pack([o])
            obs_td = venv._obs
            done = bool(term or trunc)
            steps += 1
            lift_max = max(lift_max, float(env.d.xpos[env.obj_body][2] - env.table_z))
            snap()
        print("  回合 %d: %s  步数 %d  最高离桌 %.1f cm"
              % (ep + 1, "成功" if info["success"] else "失败",
                 steps, lift_max * 100))

    ren.close()
    vw = cv2.VideoWriter(args.out, cv2.VideoWriter_fourcc(*"mp4v"), FPS, (VW * 2, VH))
    for f in frames:
        vw.write(cv2.cvtColor(f, cv2.COLOR_RGB2BGR))
    vw.release()
    print("  %d 帧 -> %s" % (len(frames), args.out))


if __name__ == "__main__":
    main()
