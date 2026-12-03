# -*- coding: utf-8 -*-
"""RSL-RL 训练入口（对齐 mjlab 架构）。

用法:
    conda activate mujoco
    MUJOCO_GL=egl python train/train_rsl.py --iters 3 --n-envs 4 --tag smoke
"""
import argparse
import os
import sys
import time

os.environ.setdefault("MUJOCO_GL", "egl")

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "config"))

import vision_config as VC              # noqa: E402
import rsl_train_cfg as RC              # noqa: E402
from envs.vision_env import PiperVisionEnv     # noqa: E402
from envs.rsl_adapter import PiperVecEnv       # noqa: E402
from envs.subproc_vec import SubprocVecEnv      # noqa: E402

from rsl_rl.runners import OnPolicyRunner      # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--iters", type=int, default=3000)
    ap.add_argument("--n-envs", type=int, default=32)
    ap.add_argument("--tag", type=str, default="rsl_v1")
    ap.add_argument("--device", type=str, default="cuda")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--n-workers", type=int, default=0,
                    help=">0 用多进程；0 表示单进程")
    ap.add_argument("--stage", type=int, default=0,
                    help="课程阶段 1/2/3 (0=用配置默认)")
    ap.add_argument("--resume", type=str, default="",
                    help="从 checkpoint 继续训练")
    args = ap.parse_args()

    if args.stage > 0:
        VC.ENV["stage"] = args.stage
        print(f"  课程阶段: {args.stage}")
    log_dir = os.path.join(RC.RUNS, args.tag)
    os.makedirs(log_dir, exist_ok=True)

    print("=" * 70)
    print(f"RSL-RL 训练  tag={args.tag}")
    print(f"  环境数 {args.n_envs}   每环境步数 {RC.TRAIN_CFG['num_steps_per_env']}"
          f"   迭代 {args.iters}   设备 {args.device}")
    print(f"  obs_groups: {RC.TRAIN_CFG['obs_groups']}")
    print(f"  actor={RC.TRAIN_CFG['actor']['class_name']}  "
          f"critic={RC.TRAIN_CFG['critic']['class_name']}")
    print("=" * 70)

    if args.n_workers > 0:
        def env_fn(seed):
            return PiperVisionEnv(seed=seed)
        venv = SubprocVecEnv(env_fn, args.n_envs, n_workers=args.n_workers,
                             device=args.device, seed=args.seed)
        print(f"  多进程: {args.n_workers} worker x 约 {args.n_envs//args.n_workers} 环境")
    else:
        envs = [PiperVisionEnv(seed=args.seed + i) for i in range(args.n_envs)]
        venv = PiperVecEnv(envs, device=args.device)
        print("  单进程 (串行)")

    obs = venv.get_observations()
    print(f"  观测组: {[(k, tuple(v.shape)) for k, v in obs.items()]}")
    print(f"  num_envs={venv.num_envs} num_actions={venv.num_actions} "
          f"max_ep_len={venv.max_episode_length}")

    runner = OnPolicyRunner(venv, RC.TRAIN_CFG, log_dir=log_dir, device=args.device)
    if args.resume:
        runner.load(args.resume, strict=True, map_location=args.device)
        print(f"  继续训练: {args.resume}")
    t0 = time.perf_counter()
    runner.learn(num_learning_iterations=args.iters, init_at_random_ep_len=True)
    dt = time.perf_counter() - t0
    total = args.iters * venv.num_envs * RC.TRAIN_CFG["num_steps_per_env"]
    print(f"\n完成: {dt/60:.1f} 分钟, {total/1e6:.2f}M 步, "
          f"{total/max(dt,1e-6):,.0f} 步/秒")
    print(f"日志: {log_dir}")


if __name__ == "__main__":
    main()
