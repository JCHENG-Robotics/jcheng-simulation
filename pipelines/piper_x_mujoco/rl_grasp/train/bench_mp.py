# -*- coding: utf-8 -*-
"""多进程扩展性基准：不同 worker 数 / 环境数下的吞吐。"""
import os
import sys
import time

os.environ.setdefault("MUJOCO_GL", "egl")
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "config"))

import numpy as np
import torch
from envs.vision_env import PiperVisionEnv
from envs.subproc_vec import SubprocVecEnv


def bench(n_envs, n_workers, steps=100):
    def env_fn(seed):
        return PiperVisionEnv(seed=seed)

    t0 = time.perf_counter()
    vec = SubprocVecEnv(env_fn, n_envs, n_workers=n_workers, device="cuda", seed=0)
    t_init = time.perf_counter() - t0

    acts = torch.zeros(n_envs, 7, device="cuda")
    # 预热
    for _ in range(5):
        vec.step(acts)
    t0 = time.perf_counter()
    for _ in range(steps):
        vec.step(acts)
    dt = time.perf_counter() - t0
    vec.close()
    return n_envs * steps / dt, t_init


if __name__ == "__main__":
    print(f"{'环境数':>8}{'worker':>8}{'步/秒':>10}{'每步环境数/秒':>14}{'初始化':>9}")
    for n, w in ((4, 0), (8, 4), (8, 8), (16, 8), (16, 16), (32, 16), (32, 32), (64, 32)):
        if w == 0:
            # 单进程对照
            def env_fn(seed):
                return PiperVisionEnv(seed=seed)
            t0 = time.perf_counter()
            from envs.rsl_adapter import PiperVecEnv
            envs = [env_fn(i) for i in range(n)]
            vec = PiperVecEnv(envs, device="cuda")
            t_init = time.perf_counter() - t0
            acts = torch.zeros(n, 7, device="cuda")
            for _ in range(5):
                vec.step(acts)
            t0 = time.perf_counter()
            for _ in range(100):
                vec.step(acts)
            dt = time.perf_counter() - t0
            rate = n * 100 / dt
        else:
            rate, t_init = bench(n, w)
        print(f"{n:>8}{w if w else '单进程':>8}{rate:>10.0f}{rate:>14.0f}{t_init:>8.2f}s")
