# -*- coding: utf-8 -*-
"""把 PiperVisionEnv 列表包装成 RSL-RL 的 VecEnv 接口。

RSL-RL 要求:
    num_envs / num_actions / max_episode_length / episode_length_buf / device / cfg
    get_observations() -> TensorDict
    step(actions)      -> (TensorDict, rewards, dones, extras)

观测用 TensorDict，每个键是一个"观测组"，由 cfg["obs_groups"] 决定哪个组喂给 actor/critic。
"""
import numpy as np
import torch
from tensordict import TensorDict
from rsl_rl.env import VecEnv


class PiperVecEnv(VecEnv):
    def __init__(self, envs, device="cuda"):
        self.envs = envs
        self.num_envs = len(envs)
        self.num_actions = int(envs[0].action_space.shape[0])
        self.max_episode_length = int(envs[0].max_steps)
        self.device = device
        self.cfg = {"num_envs": self.num_envs}
        self.episode_length_buf = torch.zeros(self.num_envs, dtype=torch.long, device=device)
        self._obs = None
        self.reset_all()

    # ------------------------------------------------------------ 内部
    def _pack(self, obs_list):
        actor = np.stack([o["actor"] for o in obs_list])
        critic = np.stack([o["critic"] for o in obs_list])
        cam = np.stack([o["camera"] for o in obs_list])          # (N, C, H, W) uint8
        return TensorDict(
            {
                "actor": torch.as_tensor(actor, device=self.device, dtype=torch.float32),
                "critic": torch.as_tensor(critic, device=self.device, dtype=torch.float32),
                "camera": torch.as_tensor(cam, device=self.device, dtype=torch.float32) / 255.0,
            },
            batch_size=[self.num_envs],
        )

    # ------------------------------------------------------------ 接口
    def reset_all(self):
        obs_list = [env.reset()[0] for env in self.envs]
        self.episode_length_buf[:] = 0
        self._obs = self._pack(obs_list)
        return self._obs

    def get_observations(self):
        return self._obs

    def step(self, actions):
        a = actions.detach().cpu().numpy()
        obs_list, rews, dones, timeouts = [], [], [], []
        for i, env in enumerate(self.envs):
            o, r, term, trunc, info = env.step(a[i])
            timed_out = float(trunc and not term)
            if term or trunc:
                o, _ = env.reset()
                self.episode_length_buf[i] = 0
            else:
                self.episode_length_buf[i] += 1
            obs_list.append(o)
            rews.append(r)
            dones.append(float(term or trunc))
            timeouts.append(timed_out)
        self._obs = self._pack(obs_list)
        extras = {
            "time_outs": torch.tensor(timeouts, device=self.device, dtype=torch.float32),
            "log": {},
        }
        return (
            self._obs,
            torch.tensor(rews, device=self.device, dtype=torch.float32),
            torch.tensor(dones, device=self.device, dtype=torch.bool),
            extras,
        )

    def close(self):
        for env in self.envs:
            env.close()
