# -*- coding: utf-8 -*-
"""单配置基准: python bench_one.py <n_envs> <n_workers>
   每个配置在独立进程里跑, 避免父进程先建 EGL 上下文再 fork 的问题。
"""
import os
import sys
import time

os.environ.setdefault("MUJOCO_GL", "egl")
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "config"))

import torch
from envs.vision_env import PiperVisionEnv
from envs.subproc_vec import SubprocVecEnv

n = int(sys.argv[1])
w = int(sys.argv[2])
steps = int(sys.argv[3]) if len(sys.argv) > 3 else 40

t0 = time.perf_counter()
vec = SubprocVecEnv(lambda s: PiperVisionEnv(seed=s), n, n_workers=w,
                    device="cuda", seed=0)
t_init = time.perf_counter() - t0

a = torch.zeros(n, 7, device="cuda")
for _ in range(3):
    vec.step(a)
t0 = time.perf_counter()
for _ in range(steps):
    vec.step(a)
dt = time.perf_counter() - t0
print(f"{n:>4} env / {w:>2} worker: {n*steps/dt:>7.0f} 步/秒   "
      f"(初始化 {t_init:.1f}s)", flush=True)
vec.close()
