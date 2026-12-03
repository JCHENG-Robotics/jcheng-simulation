# -*- coding: utf-8 -*-
"""多进程向量环境（共享内存 + 屏障同步）。

结构:
    主进程  ←共享内存→  8 个 worker 进程，每个持有若干环境
    - 观测/奖励/动作放在 RawArray 里，零拷贝
    - 用 Barrier 做同步，每个控制步两次握手

对外接口与 PiperVecEnv 一致（可直接喂给 RSL-RL）。
"""
import multiprocessing as mp
import os

import numpy as np
import torch
from tensordict import TensorDict
from rsl_rl.env import VecEnv

_CMD_IDLE, _CMD_STEP, _CMD_RESET, _CMD_STOP = 0, 1, 2, 3


def _worker(rank, n_local, env_fn, bufs, cmd, barrier, seed0):
    """worker 主循环：读动作 → step → 写观测."""
    os.environ.setdefault("MUJOCO_GL", "egl")
    import vision_config as VC  # noqa
    import envs.vision_env as VE
    # fork 会继承父进程的渲染器/模型缓存, EGL 上下文在子进程里无效, 必须清掉
    VE._RENDERERS.clear()
    VE._MODEL_CACHE.clear()

    H, W = VC.CAMERA["height"], VC.CAMERA["width"]
    n_stack = VC.CAMERA["frame_stack"]
    C = n_stack * 3
    n_a = bufs["n_actor"]
    n_c = bufs["n_critic"]
    n_envs = bufs["n_envs"]

    actor = np.frombuffer(bufs["actor"], dtype=np.float32).reshape(n_envs, n_a)
    critic = np.frombuffer(bufs["critic"], dtype=np.float32).reshape(n_envs, n_c)
    cam = np.frombuffer(bufs["cam"], dtype=np.uint8).reshape(n_envs, C, H, W)
    rew = np.frombuffer(bufs["rew"], dtype=np.float32)
    done = np.frombuffer(bufs["done"], dtype=np.uint8)
    tout = np.frombuffer(bufs["timeout"], dtype=np.uint8)
    act = np.frombuffer(bufs["act"], dtype=np.float32).reshape(n_envs, bufs["n_act"])

    envs = [env_fn(seed0 + rank * n_local + i) for i in range(n_local)]
    idx = [rank * n_local + i for i in range(n_local)]

    obs_list = [e.reset()[0] for e in envs]
    for k, i in enumerate(idx):
        actor[i] = obs_list[k]["actor"]
        critic[i] = obs_list[k]["critic"]
        cam[i] = obs_list[k]["camera"]

    barrier.wait()                      # 初始观测就绪

    while True:
        barrier.wait()                  # 等主进程发指令
        c = cmd[0]
        if c == _CMD_STOP:
            break
        if c == _CMD_RESET:
            obs_list = [e.reset()[0] for e in envs]
            for k, i in enumerate(idx):
                actor[i] = obs_list[k]["actor"]
                critic[i] = obs_list[k]["critic"]
                cam[i] = obs_list[k]["camera"]
                rew[i] = 0.0
                done[i] = 0
                tout[i] = 0
            barrier.wait()
            continue

        # STEP
        for k, (e, i) in enumerate(zip(envs, idx)):
            o, r, term, trunc, info = e.step(act[i])
            rew[i] = r
            done[i] = 1 if (term or trunc) else 0
            tout[i] = 1 if (trunc and not term) else 0
            if term or trunc:
                o, _ = e.reset()
            actor[i] = o["actor"]
            critic[i] = o["critic"]
            cam[i] = o["camera"]
        barrier.wait()

    for e in envs:
        try:
            e.close()
        except Exception:
            pass


class SubprocVecEnv(VecEnv):
    def __init__(self, env_fn, n_envs, n_workers=None, device="cuda", seed=0):
        import vision_config as VC

        self.n_envs = n_envs
        self.num_envs = n_envs
        self.device = device
        self.cfg = {"num_envs": n_envs}
        n_workers = n_workers or max(1, min(16, n_envs))
        n_workers = min(n_workers, n_envs)
        self.n_workers = n_workers
        per = n_envs // n_workers
        self.local = [per + (1 if i < n_envs % n_workers else 0) for i in range(n_workers)]

        H, W = VC.CAMERA["height"], VC.CAMERA["width"]
        self.C = VC.CAMERA["frame_stack"] * 3
        self.H, self.W = H, W

        # 维度直接由配置推出 (不在父进程建环境, 避免 fork 时继承 EGL 上下文)
        e = VC.ENV
        self.n_act = 7                                  # 6 关节 + 夹爪
        self.n_actor = 3 * self.n_act                   # 关节角 + 速度 + 上一步动作
        self.n_critic = self.n_actor + 3 + 3 + 3 + 1    # + 相对向量(2) + 轴向 + 高度
        self.max_episode_length = int(round(e["episode_s"] * e["control_hz"]))

        self.bufs = {
            "actor": mp.RawArray("f", n_envs * self.n_actor),
            "critic": mp.RawArray("f", n_envs * self.n_critic),
            "cam": mp.RawArray("B", n_envs * self.C * H * W),
            "rew": mp.RawArray("f", n_envs),
            "done": mp.RawArray("B", n_envs),
            "timeout": mp.RawArray("B", n_envs),
            "act": mp.RawArray("f", n_envs * self.n_act),
            "n_envs": n_envs, "n_actor": self.n_actor, "n_critic": self.n_critic,
            "n_act": self.n_act,
        }
        self.cmd = mp.RawArray("i", 1)
        self.barrier = mp.Barrier(n_workers + 1)
        self.episode_length_buf = torch.zeros(n_envs, dtype=torch.long, device=device)

        self.procs = []
        for r in range(n_workers):
            p = mp.Process(target=_worker, daemon=True,
                           args=(r, self.local[r], env_fn, self.bufs, self.cmd,
                                 self.barrier, seed))
            p.start()
            self.procs.append(p)

        self.barrier.wait()             # 等所有 worker 初始化完成
        self._read_buffers()
        self.num_actions = self.n_act

    # ------------------------------------------------------------ 内部
    def _read_buffers(self):
        actor = np.frombuffer(self.bufs["actor"], dtype=np.float32).reshape(
            self.n_envs, self.n_actor)
        critic = np.frombuffer(self.bufs["critic"], dtype=np.float32).reshape(
            self.n_envs, self.n_critic)
        cam = np.frombuffer(self.bufs["cam"], dtype=np.uint8).reshape(
            self.n_envs, self.C, self.H, self.W)
        self._obs = TensorDict(
            {
                "actor": torch.as_tensor(actor.copy(), device=self.device, dtype=torch.float32),
                "critic": torch.as_tensor(critic.copy(), device=self.device, dtype=torch.float32),
                "camera": torch.as_tensor(cam.copy(), device=self.device, dtype=torch.float32) / 255.0,
            },
            batch_size=[self.n_envs],
        )
        self._rew = torch.as_tensor(
            np.frombuffer(self.bufs["rew"], dtype=np.float32).copy(), device=self.device)
        self._done = torch.as_tensor(
            np.frombuffer(self.bufs["done"], dtype=np.uint8).copy(), device=self.device).bool()
        self._tout = torch.as_tensor(
            np.frombuffer(self.bufs["timeout"], dtype=np.uint8).copy(),
            device=self.device, dtype=torch.float32)

    # ------------------------------------------------------------ 接口
    def get_observations(self):
        return self._obs

    def reset_all(self):
        self.cmd[0] = _CMD_RESET
        self.barrier.wait()
        self.barrier.wait()
        self._read_buffers()
        self.episode_length_buf[:] = 0
        return self._obs

    def step(self, actions):
        a = actions.detach().cpu().numpy().astype(np.float32)
        act = np.frombuffer(self.bufs["act"], dtype=np.float32).reshape(
            self.n_envs, self.n_act)
        act[:] = a
        self.cmd[0] = _CMD_STEP
        self.barrier.wait()             # 通知 worker 开始
        self.barrier.wait()             # 等 worker 完成
        self._read_buffers()
        self.episode_length_buf[:] = torch.where(
            self._done, torch.zeros_like(self.episode_length_buf),
            self.episode_length_buf + 1)
        return self._obs, self._rew, self._done, {"time_outs": self._tout, "log": {}}

    def close(self):
        if getattr(self, "procs", None):
            self.cmd[0] = _CMD_STOP
            try:
                self.barrier.wait()
            except Exception:
                pass
            for p in self.procs:
                p.join(timeout=2)
            self.procs = []
