# -*- coding: utf-8 -*-
"""评估训练好的策略: 跑 N 个回合统计成功率。

用法: python train/eval_rsl.py --ckpt runs/rsl_v1/model_3000.pt --episodes 20
"""
import argparse
import os
import sys

os.environ.setdefault("MUJOCO_GL", "egl")
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "config"))

import numpy as np
import torch

import rsl_train_cfg as RC
from envs.vision_env import PiperVisionEnv
from envs.rsl_adapter import PiperVecEnv
from rsl_rl.runners import OnPolicyRunner


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ckpt", type=str, default="")
    ap.add_argument("--episodes", type=int, default=20)
    ap.add_argument("--device", type=str, default="cuda")
    ap.add_argument("--tag", type=str, default="rsl_v1")
    ap.add_argument("--stage", type=int, default=0)
    args = ap.parse_args()

    ckpt = args.ckpt
    if not ckpt:
        d = os.path.join(RC.RUNS, args.tag)
        cks = [f for f in os.listdir(d) if f.startswith("model_")]
        cks.sort(key=lambda s: int("".join(c for c in s if c.isdigit()) or 0))
        ckpt = os.path.join(d, cks[-1])
    print("加载:", ckpt)

    if args.stage > 0:
        import vision_config as VC
        VC.ENV["stage"] = args.stage
    env = PiperVisionEnv(seed=999)
    venv = PiperVecEnv([env], device=args.device)
    runner = OnPolicyRunner(venv, RC.TRAIN_CFG, log_dir=None, device=args.device)
    runner.load(ckpt, strict=True, map_location=args.device)
    policy = runner.alg.actor
    policy.eval()

    succ = 0
    lifts, dists, lens = [], [], []
    for ep in range(args.episodes):
        env.reset(seed=999 + ep)                 # ★ 每回合必须重置
        venv._obs = venv._pack([env._obs()])
        obs_td = venv._obs
        done = False
        steps = 0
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
        s = bool(info["success"])
        succ += int(s)
        h = float(env.d.xpos[env.obj_body][2] - env.table_z)
        d_ = float(np.linalg.norm(env.d.xpos[env.obj_body] - env.target))
        lifts.append(h)
        dists.append(d_)
        lens.append(steps)
        print("  回合 %2d: %s  步数 %3d  离桌 %5.1f cm  到目标 %5.1f cm"
              % (ep + 1, "成功" if s else "失败", steps, h * 100, d_ * 100))

    n = args.episodes
    print()
    print("  成功率 %d/%d = %.0f%%" % (succ, n, succ / n * 100))
    print("  平均离桌高度 %.1f cm (最高 %.1f cm)" % (np.mean(lifts) * 100, np.max(lifts) * 100))
    print("  平均到目标距离 %.1f cm" % (np.mean(dists) * 100))


if __name__ == "__main__":
    main()
