#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""VLA 后训练：残差 PPO（冻结 pi05，只训练一个小的残差网络）。

目的：跑通「环境 ↔ VLA 推理 ↔ 奖励 ↔ PPO 更新 ↔ checkpoint」整条链路。
即使成功率暂时为 0，密集奖励也能提供梯度，可以看到 loss / reward 在变化。

用法:
    MUJOCO_GL=egl python train/residual_ppo.py --iters 20
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time

os.environ.setdefault("MUJOCO_GL", "egl")

import numpy as np  # noqa: E402
import torch  # noqa: E402
import torch.nn as nn  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = os.path.dirname(HERE)
sys.path.insert(0, PROJECT)

from envs.grasp_env import GraspEnv, TASK_TEXT  # noqa: E402
from lerobot.policies.pi05 import PI05Policy  # noqa: E402
from lerobot.processor import PolicyProcessorPipeline  # noqa: E402

CKPT = "/tmp/ckpt_pi05"
IMG_KEYS = ("top", "left_wrist", "right_wrist")
RES_MAX = 8.0          # 残差上限（百分比单位，8% ≈ 8.6°）


class ResidualActorCritic(nn.Module):
    """输入: 14 维状态 + 14 维 VLA 动作 -> 残差均值 + 价值"""

    def __init__(self, obs_dim=28, act_dim=14, hidden=128):
        super().__init__()
        self.body = nn.Sequential(
            nn.Linear(obs_dim, hidden), nn.Tanh(),
            nn.Linear(hidden, hidden), nn.Tanh(),
        )
        self.mu = nn.Linear(hidden, act_dim)
        self.v = nn.Linear(hidden, 1)
        self.log_std = nn.Parameter(torch.full((act_dim,), -1.5))  # std≈0.22

    def forward(self, x):
        h = self.body(x)
        return self.mu(h), self.v(h).squeeze(-1), self.log_std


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
    ap.add_argument("--iters", type=int, default=20)
    ap.add_argument("--episodes", type=int, default=8)
    ap.add_argument("--steps", type=int, default=150)
    ap.add_argument("--epochs", type=int, default=4)
    ap.add_argument("--lr", type=float, default=3e-4)
    ap.add_argument("--gamma", type=float, default=0.99)
    ap.add_argument("--lam", type=float, default=0.95)
    ap.add_argument("--clip", type=float, default=0.2)
    ap.add_argument("--save-dir", default="train/runs")
    args = ap.parse_args()

    os.makedirs(os.path.join(PROJECT, args.save_dir), exist_ok=True)

    # ---- VLA（冻结，只推理） ----
    vla = PI05Policy.from_pretrained(CKPT).eval()
    for p in vla.parameters():
        p.requires_grad_(False)
    pre = PolicyProcessorPipeline.from_pretrained(CKPT, config_filename="policy_preprocessor.json")
    post = PolicyProcessorPipeline.from_pretrained(CKPT, config_filename="policy_postprocessor.json")

    # ---- 残差策略 ----
    net = ResidualActorCritic()
    opt = torch.optim.Adam(net.parameters(), lr=args.lr)
    env = GraspEnv()

    def tip_pos():
        m, d = env.m, env.d
        return 0.5 * (d.xpos[m.body("gripper_link1_R").id] + d.xpos[m.body("gripper_link2_R").id])

    def vla_chunk(obs):
        b = pre(obs_to_batch(obs))
        with torch.no_grad():
            out = vla.predict_action_chunk(b)
        acts = post({"action": out})["action"][0].float().cpu().numpy()
        return [np.clip(acts[i], -100, 100) for i in range(len(acts))]

    hist = []
    for it in range(args.iters):
        t0 = time.perf_counter()
        buf = {k: [] for k in ("x", "a_vla", "a", "logp", "v", "r", "done")}
        ep_stats = []

        for ep in range(args.episodes):
            obs = env.reset()
            chunk, ci = [], 0
            prev_d = None
            obj0_z = env.obj_z0
            for t in range(args.steps):
                if ci >= len(chunk):
                    chunk = vla_chunk(obs)
                    ci = 0
                a_vla = chunk[ci]
                ci += 1

                x = np.concatenate([obs["state"], a_vla]).astype(np.float32)
                xt = torch.from_numpy(x)
                with torch.no_grad():
                    mu, v, log_std = net(xt)
                    std = log_std.exp()
                    eps_t = torch.randn_like(mu)
                    u = mu + std * eps_t
                    logp = (-0.5 * eps_t ** 2 - log_std - 0.5 * np.log(2 * np.pi)).sum()
                residual = (torch.tanh(u) * RES_MAX).numpy()
                a = np.clip(a_vla + residual, -100, 100)

                obs, info = env.step(a)
                tip = tip_pos()
                dist = float(np.linalg.norm(tip - info["obj_pos"]))

                # ---- 密集奖励 ----
                r = 0.0
                if prev_d is not None:
                    r += 10.0 * (prev_d - dist)          # 接近物块
                prev_d = dist
                r -= 0.02                                 # 时间罚
                r -= 0.01 * float(np.sum(residual ** 2)) / 14.0
                r += 2.0 * float(info["obj_lift"] > -0.002)   # 碰到/托住
                if info["obj_lift"] > 0.05:
                    r += 20.0

                done = bool(info["success"])
                for k, val in (("x", x), ("a_vla", a_vla), ("a", a),
                               ("logp", float(logp)), ("v", float(v)),
                               ("r", float(r)), ("done", done)):
                    buf[k].append(val)
                if done:
                    break
            ep_stats.append({"lift": float(info["obj_lift"]),
                             "success": bool(info["success"]),
                             "steps": t + 1})

        # ---- 计算 GAE ----
        R, adv, last = 0.0, [], 0.0
        for t in reversed(range(len(buf["r"]))):
            mask = 0.0 if buf["done"][t] else 1.0
            delta = buf["r"][t] + args.gamma * last * mask - buf["v"][t]
            adv.insert(0, delta)
            last = buf["v"][t] + args.gamma * args.lam * delta * mask
        adv = np.array(adv, dtype=np.float32)
        ret = adv + np.array(buf["v"], dtype=np.float32)
        adv = (adv - adv.mean()) / (adv.std() + 1e-8)

        X = torch.from_numpy(np.stack(buf["x"]))
        A_VLA = torch.from_numpy(np.stack(buf["a_vla"]).astype(np.float32))
        A_OLD = torch.from_numpy(np.stack(buf["a"]).astype(np.float32))
        LOGP_OLD = torch.tensor(buf["logp"], dtype=torch.float32)
        ADV = torch.from_numpy(adv)
        RET = torch.from_numpy(ret)

        # ---- PPO 更新 ----
        loss_v = torch.tensor(0.0)
        for _ in range(args.epochs):
            mu, v, log_std = net(X)
            std = log_std.exp()
            u = torch.atanh(torch.clamp((A_OLD - A_VLA) / RES_MAX, -0.999, 0.999))
            logp = (-0.5 * ((u - mu) / std) ** 2 - log_std - 0.5 * np.log(2 * np.pi)).sum(-1)
            ratio = (logp - LOGP_OLD).exp()
            s1 = ratio * ADV
            s2 = torch.clamp(ratio, 1 - args.clip, 1 + args.clip) * ADV
            loss_pi = -torch.min(s1, s2).mean()
            loss_v = ((v - RET) ** 2).mean()
            loss = loss_pi + 0.5 * loss_v
            opt.zero_grad()
            loss.backward()
            nn.utils.clip_grad_norm_(net.parameters(), 0.5)
            opt.step()

        succ = sum(e["success"] for e in ep_stats)
        lift = float(np.mean([e["lift"] for e in ep_stats])) * 1000
        rmean = float(np.mean(buf["r"]))
        hist.append({"iter": it, "reward": rmean, "lift_mm": lift, "succ": succ,
                     "loss_pi": float(loss_pi), "loss_v": float(loss_v),
                     "steps": len(buf["r"])})
        print(f"[{it:>3}] 奖励 {rmean:+.3f}  抬升 {lift:+.1f}mm  成功 {succ}/{args.episodes}"
              f"  步数 {len(buf['r']):>5}  loss_pi {float(loss_pi):+.4f} "
              f"loss_v {float(loss_v):.4f}  {time.perf_counter()-t0:.1f}s")

    env.close()
    out = os.path.join(PROJECT, args.save_dir, "residual_ppo_hist.json")
    json.dump(hist, open(out, "w"), indent=2)
    torch.save(net.state_dict(), os.path.join(PROJECT, args.save_dir, "residual_ppo.pt"))
    print(f"\n已保存: {out}")
    print(f"已保存: {os.path.join(PROJECT, args.save_dir, 'residual_ppo.pt')}")


if __name__ == "__main__":
    main()
