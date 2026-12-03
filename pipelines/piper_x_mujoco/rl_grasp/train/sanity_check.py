# -*- coding: utf-8 -*-
"""环境自检：随机策略跑若干回合，检查 obs/奖励/终止是否正常。

用法:
    conda activate mujoco
    python train/sanity_check.py                 # 跑 3 回合
    python train/sanity_check.py --steps 2000    # 指定步数
"""
import argparse
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

from envs.piper_grasp_env import PiperGraspEnv  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--episodes", type=int, default=3)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--zero", action="store_true", help="用全零动作而不是随机动作")
    args = ap.parse_args()

    env = PiperGraspEnv(seed=args.seed)
    print("=" * 60)
    print("环境自检")
    print("=" * 60)
    print(f"  obs 维度      : {env.observation_space.shape[0]}")
    print(f"  act 维度      : {env.action_space.shape[0]}")
    print(f"  物理步长      : {env.timestep*1000:.1f} ms")
    print(f"  每控制步物理步: {env.n_sub}")
    print(f"  最大步数      : {env.max_steps} ({env.max_steps/env.max_steps/1:.0f} 步 = 20 s)")
    print(f"  关节          : {env.joints}")
    print(f"  关节限位 lo   : {np.round(env.j_lo, 3)}")
    print(f"  关节限位 hi   : {np.round(env.j_hi, 3)}")
    print(f"  动作缩放      : {env.scale}")
    print(f"  目标点        : {env.target}")
    print(f"  末端 geoms    : {len(env.ee_geoms)}  地面/桌子 geoms: {len(env.ground_geoms)}")
    print()

    rng = np.random.default_rng(args.seed)
    all_rew, all_len, all_succ, all_force = [], [], [], []
    t0 = time.perf_counter()
    total_steps = 0

    for ep in range(args.episodes):
        obs, _ = env.reset(seed=args.seed + ep)
        assert obs.shape == env.observation_space.shape, "obs 形状不对"
        assert np.all(np.isfinite(obs)), "obs 有 NaN/Inf"

        ep_rew, done, trunc = 0.0, False, False
        max_force, max_dist = 0.0, 0.0
        while not (done or trunc):
            act = np.zeros(env.action_space.shape[0]) if args.zero else rng.uniform(-1, 1, env.action_space.shape)
            obs, r, done, trunc, info = env.step(act)
            if not np.isfinite(r):
                raise SystemExit(f"!! 第 {ep+1} 回合 reward 出现非有限值: {r}")
            ep_rew += r
            max_force = max(max_force, info["force"])
            max_dist = max(max_dist, info["dist"])
            total_steps += 1

        all_rew.append(ep_rew)
        all_len.append(env.steps)
        all_succ.append(info["success"])
        all_force.append(max_force)
        tag = "成功" if info["success"] else ("超时" if trunc else "撞桌终止")
        print(f"  回合 {ep+1}: 长度 {env.steps:4d}  累计奖励 {ep_rew:8.2f}  "
              f"最终距离 {info['dist']:.3f}  最大撞力 {max_force:6.1f}N  结束原因: {tag}")

    dt = time.perf_counter() - t0
    print()
    print(f"  平均奖励      : {np.mean(all_rew):.2f}")
    print(f"  平均长度      : {np.mean(all_len):.0f}")
    print(f"  成功率        : {np.mean(all_succ)*100:.0f}%")
    print(f"  吞吐          : {total_steps/dt:.0f} 步/秒 (单进程)")
    print(f"  观测末帧范围  : [{obs.min():.2f}, {obs.max():.2f}]")
    print()
    print("自检通过 ✓" if np.all(np.isfinite(all_rew)) else "自检失败 ✗")


if __name__ == "__main__":
    main()
