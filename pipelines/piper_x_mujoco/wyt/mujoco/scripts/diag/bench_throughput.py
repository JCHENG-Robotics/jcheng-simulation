#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""仿真吞吐量基准测试。

测三件事:
    1. 纯物理步进速度 (不开渲染)
    2. 渲染速度 (不同分辨率 / 不同相机)
    3. 组合环境步 (控制周期 + 渲染) + 多进程扩展性

用法:
    conda activate mujoco && python scripts/bench_throughput.py
    容器内: MUJOCO_GL=egl python scripts/bench_throughput.py
"""
import multiprocessing as mp
import os
import sys
import time

os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = HERE
while not os.path.isdir(os.path.join(PROJECT, 'scenes')):
    PROJECT = os.path.dirname(PROJECT)
sys.path.insert(0, os.path.join(PROJECT, "config"))
import sim_config as sc  # noqa: E402

XML = os.path.join(PROJECT, "scenes", sc.SIM["scene"]["name"] + ".xml")


def load():
    m = mujoco.MjModel.from_xml_path(XML)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    return m, d


def bench_physics(n=3000):
    m, d = load()
    for _ in range(200):                     # 预热
        mujoco.mj_step(m, d)
    t0 = time.perf_counter()
    for _ in range(n):
        mujoco.mj_step(m, d)
    dt = time.perf_counter() - t0
    return n / dt, dt / n * 1e6              # steps/s, us/step


def bench_render(res_list=((224, 224), (320, 240), (1280, 800)), frames=20):
    m, d = load()
    out = {}
    for (w, h) in res_list:
        r = mujoco.Renderer(m, h, w)
        cam = mujoco.MjvCamera()
        cam.lookat[:] = [0.65, 0.0, 0.40]
        cam.distance = 1.8
        for _ in range(3):                   # 预热
            r.update_scene(d, cam)
            r.render()
        t0 = time.perf_counter()
        for _ in range(frames):
            r.update_scene(d, cam)
            img = r.render()
        dt = time.perf_counter() - t0
        # 相机视角
        cid = m.camera("wrist_cam").id
        t1 = time.perf_counter()
        for _ in range(frames):
            r.update_scene(d, camera=cid)
            r.render()
        dt2 = time.perf_counter() - t1
        r.close()
        out[(w, h)] = (dt / frames * 1000, dt2 / frames * 1000, img.shape)
    return out


def bench_env_step(ctrl_hz=20.0, render_res=(224, 224), cam_name="wrist_cam", iters=40):
    """模拟一次 RL 环境步: 推进一个控制周期 + 渲染一张图"""
    m, d = load()
    n_sub = max(1, int(round(1.0 / ctrl_hz / m.opt.timestep)))
    r = mujoco.Renderer(m, render_res[1], render_res[0])
    cid = m.camera(cam_name).id
    mujoco.mj_forward(m, d)
    for _ in range(2):
        r.update_scene(d, camera=cid)
        r.render()
    t0 = time.perf_counter()
    for _ in range(iters):
        for _ in range(n_sub):
            mujoco.mj_step(m, d)
        r.update_scene(d, camera=cid)
        r.render()
    dt = time.perf_counter() - t0
    r.close()
    return iters / dt, dt / iters * 1000, n_sub


def _worker(n_steps, out):
    m, d = load()
    t0 = time.perf_counter()
    for _ in range(n_steps):
        mujoco.mj_step(m, d)
    out.put(n_steps / (time.perf_counter() - t0))


def bench_multi(nproc_list=(1, 2, 4, 8), seconds=1.0):
    res = {}
    for p in nproc_list:
        n_steps = 1500
        q = mp.Queue()
        procs = [mp.Process(target=_worker, args=(n_steps, q)) for _ in range(p)]
        t0 = time.perf_counter()
        for pr in procs:
            pr.start()
        rates = [q.get() for _ in procs]
        for pr in procs:
            pr.join()
        wall = time.perf_counter() - t0
        res[p] = sum(rates)
    return res


def main():
    print("=" * 62)
    print("仿真吞吐量基准  (场景: %s)" % os.path.basename(XML))
    print("=" * 62)
    print(f"CPU 核数: {os.cpu_count()}   MUJOCO_GL={os.environ.get('MUJOCO_GL')}")

    rate, us = bench_physics()
    print(f"\n[1] 纯物理步进")
    print(f"    单环境: {rate:,.0f} 步/秒   ({us:.1f} μs/步)")

    print(f"\n[2] 渲染 (单帧耗时, 自由视角 / 相机视角)")
    for (w, h), (ms1, ms2, shape) in bench_render().items():
        print(f"    {w:>4}x{h:<4}  {ms1:6.2f} ms/帧   {ms2:6.2f} ms/帧   (出图 {shape})")

    for hz in (10.0, 20.0):
        eps, ms, nsub = bench_env_step(ctrl_hz=hz)
        print(f"\n[3] 完整环境步 (控制 {hz} Hz = {nsub} 物理步 + 1 张 224x224)")
        print(f"    单环境: {eps:,.1f} 步/秒   ({ms:.1f} ms/步)")

    print(f"\n[4] 多进程物理扩展")
    mr = bench_multi()
    base = mr.get(1, 1)
    for p, r in mr.items():
        print(f"    {p} 进程: {r:>12,.0f} 步/秒   (加速比 {r/base:.2f}x)")

    print("\n" + "=" * 62)
    print("可行性推算")
    print("=" * 62)
    eps10, _, _ = bench_env_step(ctrl_hz=10.0, iters=20)
    for target in (1e5, 1e6, 1e7):
        s = target / eps10
        print(f"    {target:>10.0e} 环境步: {s/60:>8.1f} 分钟  (单环境 {eps10:.1f} 步/秒)")


if __name__ == "__main__":
    main()
