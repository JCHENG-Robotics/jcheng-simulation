# -*- coding: utf-8 -*-
"""PPO 训练入口（stable-baselines3 + 多进程并行环境）。

用法:
    conda activate mujoco
    python train/train_ppo.py                          # 默认 32 环境, 2e7 步
    python train/train_ppo.py --steps 2000000 --tag base   # 快速基线
    python train/train_ppo.py --n-envs 16 --steps 1000000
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

import rl_config as C  # noqa: E402
from envs.piper_grasp_env import PiperGraspEnv  # noqa: E402

from stable_baselines3 import PPO  # noqa: E402
from stable_baselines3.common.callbacks import BaseCallback, CheckpointCallback  # noqa: E402
from stable_baselines3.common.vec_env import SubprocVecEnv, VecMonitor  # noqa: E402


def make_env(rank, seed):
    def _init():
        return PiperGraspEnv(seed=seed + rank)
    return _init


class EvalCallback(BaseCallback):
    """每 N 步用确定性策略跑几回合，打印/记录成功率。"""

    def __init__(self, eval_env, every, log_path, n_ep=4, verbose=1):
        super().__init__(verbose)
        self.eval_env = eval_env
        self.every = every
        self.n_ep = n_ep
        self.log_path = log_path
        self.best = -1.0

    def _on_step(self):
        if self.num_timesteps % self.every != 0:
            return True
        succ, rets, dists = [], [], []
        for k in range(self.n_ep):
            obs, _ = self.eval_env.reset(seed=1000 + k)
            done = trunc = False
            tot = 0.0
            while not (done or trunc):
                act, _ = self.model.predict(obs, deterministic=True)
                obs, r, done, trunc, info = self.eval_env.step(act[0] if act.ndim > 1 else act)
                tot += r
            succ.append(float(info["success"]))
            rets.append(tot)
            dists.append(info["dist"])
        sr, ar, ad = np.mean(succ), np.mean(rets), np.mean(dists)
        print(f"[{self.num_timesteps:>9d}] eval 成功率 {sr*100:5.1f}%  "
              f"奖励 {ar:8.2f}  最终距离 {ad:.3f}")
        with open(self.log_path, "a") as f:
            f.write(f"{self.num_timesteps},{sr:.3f},{ar:.3f},{ad:.4f}\n")
        self.best = max(self.best, sr)
        return True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", type=int, default=C.PPO["total_steps"])
    ap.add_argument("--n-envs", type=int, default=C.PPO["n_envs"])
    ap.add_argument("--tag", type=str, default="run")
    ap.add_argument("--seed", type=int, default=C.PPO["seed"])
    ap.add_argument("--resume", type=str, default=None)
    ap.add_argument("--reaching-std", type=float, default=None)
    args = ap.parse_args()

    if args.reaching_std is not None:
        C.REWARD["reaching_std"] = args.reaching_std
        print(f"覆盖 reaching_std = {args.reaching_std}")

    run_dir = os.path.join(C.RUNS, args.tag)
    os.makedirs(run_dir, exist_ok=True)
    log_path = os.path.join(run_dir, "eval.csv")
    if not os.path.exists(log_path):
        open(log_path, "w").write("steps,success_rate,episode_return,final_dist\n")

    print("=" * 64)
    print(f"PPO 训练  tag={args.tag}  环境数={args.n_envs}  目标步数={args.steps:,}")
    print(f"  obs={27}  act={7}  lr={C.PPO['learning_rate']}  "
          f"reaching_std={C.REWARD['reaching_std']}  bringing_std={C.REWARD['bringing_std']}")
    print(f"  输出目录: {run_dir}")
    print("=" * 64)

    venv = SubprocVecEnv([make_env(i, args.seed) for i in range(args.n_envs)])
    venv = VecMonitor(venv, info_keywords=("success",))
    eval_env = PiperGraspEnv(seed=999)

    if args.resume and os.path.exists(args.resume):
        model = PPO.load(args.resume, env=venv, device="cuda")
        print(f"  从 {args.resume} 继续")
    else:
        model = PPO(
            "MlpPolicy", venv, verbose=0, device="cuda", seed=args.seed,
            n_steps=C.PPO["n_steps"], batch_size=C.PPO["batch_size"],
            n_epochs=C.PPO["n_epochs"], gamma=C.PPO["gamma"],
            gae_lambda=C.PPO["gae_lambda"], clip_range=C.PPO["clip_range"],
            ent_coef=C.PPO["ent_coef"], learning_rate=C.PPO["learning_rate"],
            max_grad_norm=C.PPO["max_grad_norm"],
            policy_kwargs={"net_arch": C.PPO["net_arch"]},
        )

    ckpt = CheckpointCallback(save_freq=max(200_000 // args.n_envs, 1),
                              save_path=os.path.join(run_dir, "ckpt"),
                              name_prefix="ppo")
    ev = EvalCallback(eval_env, every=max(args.steps // 20, 50_000),
                      log_path=log_path, n_ep=4)
    t0 = time.perf_counter()
    model.learn(total_timesteps=args.steps, callback=[ckpt, ev], progress_bar=False)
    dt = time.perf_counter() - t0

    final = os.path.join(run_dir, "final_model.zip")
    model.save(final)
    print()
    print(f"训练完成: {dt/60:.1f} 分钟   平均 {args.steps/dt:,.0f} 步/秒")
    print(f"模型: {final}")


if __name__ == "__main__":
    main()
