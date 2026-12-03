# -*- coding: utf-8 -*-
"""视觉版训练入口 (mjlab 架构: 分组观测 + 非对称 actor-critic)。

用法:
    conda activate mujoco
    MUJOCO_GL=egl python train/train_vision.py --iters 3000 --n-envs 32
"""
import argparse
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "config"))

os.environ.setdefault("MUJOCO_GL", "egl")

import vision_config as V           # noqa: E402
from envs.vision_env import PiperVisionEnv   # noqa: E402
from agents.ppo_asym import PPO     # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--iters", type=int, default=V.PPO["max_iterations"])
    ap.add_argument("--n-envs", type=int, default=V.PPO["n_envs"])
    ap.add_argument("--tag", type=str, default="vision")
    ap.add_argument("--eval-every", type=int, default=50)
    ap.add_argument("--seed", type=int, default=V.PPO["seed"])
    args = ap.parse_args()

    run_dir = os.path.join(V.RUNS, args.tag)
    os.makedirs(run_dir, exist_ok=True)
    log_path = os.path.join(run_dir, "train.csv")
    with open(log_path, "w") as f:
        f.write("iter,steps,ep_rew,success,pg_loss,v_loss,entropy,kl,clipfrac\n")

    print("=" * 70)
    print(f"视觉版训练 (mjlab 架构)  tag={args.tag}")
    print(f"  环境数 {args.n_envs}  每环境步数 {V.PPO['n_steps']}  "
          f"迭代 {args.iters}")
    print(f"  obs_groups: {V.OBS_GROUPS}")
    print(f"  图像 {V.CAMERA['height']}x{V.CAMERA['width']} x {V.CAMERA['frame_stack']} 帧")
    print("=" * 70)

    envs = [PiperVisionEnv(seed=args.seed + i) for i in range(args.n_envs)]
    obs_list = [envs[i].reset(seed=args.seed + i)[0] for i in range(args.n_envs)]

    na = obs_list[0]["actor"].shape[0]
    nc = obs_list[0]["critic"].shape[0]
    H, W = obs_list[0]["camera"].shape[1:]
    n_stack = V.CAMERA["frame_stack"]
    print(f"  actor obs {na} 维   critic obs {nc} 维   图像 {n_stack*3}x{H}x{W}")

    agent = PPO(na, nc, 7, n_stack, H, W,
                n_steps=V.PPO["n_steps"], n_envs=args.n_envs)

    steps_per_iter = args.n_envs * V.PPO["n_steps"]
    total = 0
    t0 = time.perf_counter()
    ep_rew = np.zeros(args.n_envs)
    ep_succ = np.zeros(args.n_envs, int)
    ep_cnt = 0
    rew_window, succ_window = [], []

    for it in range(1, args.iters + 1):
        for t in range(V.PPO["n_steps"]):
            # 逐环境采样
            a_list, lp_list, v_list = [], [], []
            for i in range(args.n_envs):
                a, lp, v = agent.act(obs_list[i])
                a_list.append(a[0] if a.ndim > 1 else a)
                lp_list.append(float(lp[0]) if np.ndim(lp) > 0 else float(lp))
                v_list.append(float(v[0]) if np.ndim(v) > 0 else float(v))
            next_obs = []
            for i in range(args.n_envs):
                o, r, term, trunc, info = envs[i].step(a_list[i])
                ep_rew[i] += r
                if info["success"]:
                    ep_succ[i] = 1
                d = float(term or trunc)
                if d:
                    rew_window.append(ep_rew[i])
                    succ_window.append(ep_succ[i])
                    ep_cnt += 1
                    ep_rew[i] = 0.0
                    ep_succ[i] = 0
                    o, _ = envs[i].reset()
                agent.store(t, obs_list[i], a_list[i], lp_list[i],
                            v_list[i], r, d)
                next_obs.append(o)
            obs_list = next_obs
            total += args.n_envs

        stats = agent.update(obs_list[-1])
        dt = time.perf_counter() - t0
        rw = np.mean(rew_window[-20:]) if rew_window else float("nan")
        sw = np.mean(succ_window[-20:]) if succ_window else 0.0
        print(f"[{it:4d}/{args.iters}] 步 {total/1e6:.2f}M  "
              f"回合奖励 {rw:8.2f}  成功率 {sw*100:5.1f}%  "
              f"pg {stats['pg']:+.3f}  v {stats['vl']:.3f}  "
              f"H {stats['ent']:.2f}  KL {stats['kl']:.4f}  "
              f"| {total/max(dt,1e-6):,.0f} 步/秒")
        with open(log_path, "a") as f:
            f.write(f"{it},{total},{rw:.3f},{sw:.3f},{stats['pg']:.4f},"
                    f"{stats['vl']:.4f},{stats['ent']:.4f},{stats['kl']:.5f},"
                    f"{stats['clip']:.4f}\n")

        if it % V.PPO["save_interval"] == 0:
            agent.save(os.path.join(run_dir, f"model_{it}.pt"))

    agent.save(os.path.join(run_dir, "model_final.pt"))
    print(f"\n完成: {(time.perf_counter()-t0)/60:.1f} 分钟, {total/1e6:.2f}M 步")
    print(f"模型: {os.path.join(run_dir, 'model_final.pt')}")


if __name__ == "__main__":
    main()
