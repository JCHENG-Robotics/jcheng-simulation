# -*- coding: utf-8 -*-
"""非对称 Actor-Critic PPO (mjlab 架构)。

    actor  输入 = concat(obs["actor"], CNN(obs["camera"]))
    critic 输入 = obs["critic"]          (特权信息)

组 -> 网络映射由 OBS_GROUPS 决定:
    {"actor": ("actor", "camera"), "critic": ("critic",)}
"""
import os
import sys

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "config"))
import vision_config as V  # noqa: E402


# ------------------------------------------------------------------ 工具
class RunningNorm:
    """向量观测的滑动均值/方差标准化 (mjlab: obs_normalization=True)。"""

    def __init__(self, dim, eps=1e-8):
        self.mean = np.zeros(dim, dtype=np.float64)
        self.var = np.ones(dim, dtype=np.float64)
        self.count = 1e-4
        self.eps = eps

    def update(self, x):
        x = np.asarray(x, dtype=np.float64)
        bm, bv, bc = x.mean(0), x.var(0), x.shape[0]
        delta = bm - self.mean
        tot = self.count + bc
        self.mean += delta * bc / tot
        m2 = self.var * self.count + bv * bc + delta ** 2 * self.count * bc / tot
        self.var = m2 / tot
        self.count = tot

    def __call__(self, x):
        return ((x - self.mean) / np.sqrt(self.var + self.eps)).astype(np.float32)


# ------------------------------------------------------------------ 网络
class SpatialSoftmaxCNN(nn.Module):
    """mjlab 的 SpatialSoftmaxCNNModel: 卷积 -> 空间 softmax -> 期望坐标。"""

    def __init__(self, in_ch, out_ch=(16, 32), ks=(5, 3), st=(2, 2)):
        super().__init__()
        layers, c = [], in_ch
        for oc, k, s in zip(out_ch, ks, st):
            layers += [nn.Conv2d(c, oc, k, s), nn.ELU()]
            c = oc
        self.conv = nn.Sequential(*layers)
        self.out_ch = c

    def forward(self, x):
        f = self.conv(x)                        # (B, C, h, w)
        b, c, h, w = f.shape
        p = f.view(b, c, h * w).softmax(-1)
        ys = torch.linspace(-1, 1, h, device=x.device)
        xs = torch.linspace(-1, 1, w, device=x.device)
        gy, gx = torch.meshgrid(ys, xs, indexing="ij")
        gx = gx.reshape(-1)
        gy = gy.reshape(-1)
        ex = (p * gx).sum(-1)
        ey = (p * gy).sum(-1)
        return torch.cat([ex, ey], dim=-1)      # (B, 2C)


class Actor(nn.Module):
    def __init__(self, n_actor_obs, n_act, n_stack):
        super().__init__()
        self.cnn = SpatialSoftmaxCNN(n_stack * 3, V.PPO["cnn_out_channels"],
                                     V.PPO["cnn_kernel"], V.PPO["cnn_stride"])
        feat = self.cnn.out_ch * 2 + n_actor_obs
        dims = [feat] + list(V.PPO["hidden_dims"])
        layers = []
        for a, b in zip(dims[:-1], dims[1:]):
            layers += [nn.Linear(a, b), nn.ELU()]
        self.mlp = nn.Sequential(*layers)
        self.mean = nn.Linear(dims[-1], n_act)
        self.log_std = nn.Parameter(torch.full((n_act,), float(np.log(V.PPO["init_std"]))))

    def forward(self, actor_obs, cam):
        f = self.cnn(cam.float() / 255.0)
        h = self.mlp(torch.cat([actor_obs, f], dim=-1))
        mu = self.mean(h)
        return mu, self.log_std.exp().expand_as(mu)

    def dist(self, actor_obs, cam):
        mu, std = self.forward(actor_obs, cam)
        return torch.distributions.Normal(mu, std)


class Critic(nn.Module):
    def __init__(self, n_critic_obs):
        super().__init__()
        dims = [n_critic_obs] + list(V.PPO["hidden_dims"])
        layers = []
        for a, b in zip(dims[:-1], dims[1:]):
            layers += [nn.Linear(a, b), nn.ELU()]
        layers += [nn.Linear(dims[-1], 1)]
        self.net = nn.Sequential(*layers)

    def forward(self, critic_obs):
        return self.net(critic_obs).squeeze(-1)


# ------------------------------------------------------------------ 存储
class Rollout:
    def __init__(self, n_steps, n_envs, n_act, n_cam_stack, H, W):
        self.n_steps, self.n_envs = n_steps, n_envs
        self.actor = np.zeros((n_steps, n_envs, 0), np.float32)
        self.critic = np.zeros((n_steps, n_envs, 0), np.float32)
        self.cam = np.zeros((n_steps, n_envs, n_cam_stack * 3, H, W), np.uint8)
        self.act = np.zeros((n_steps, n_envs, n_act), np.float32)
        self.logp = np.zeros((n_steps, n_envs), np.float32)
        self.val = np.zeros((n_steps, n_envs), np.float32)
        self.rew = np.zeros((n_steps, n_envs), np.float32)
        self.done = np.zeros((n_steps, n_envs), np.float32)

    def set_dims(self, na, nc):
        self.actor = np.zeros((self.n_steps, self.n_envs, na), np.float32)
        self.critic = np.zeros((self.n_steps, self.n_envs, nc), np.float32)


# ------------------------------------------------------------------ PPO
class PPO:
    def __init__(self, n_actor_obs, n_critic_obs, n_act, n_stack, H, W,
                 n_steps, n_envs, device="cuda"):
        self.device = torch.device(device)
        self.n_act = n_act
        self.actor = Actor(n_actor_obs, n_act, n_stack).to(self.device)
        self.critic = Critic(n_critic_obs).to(self.device)
        self.opt = torch.optim.Adam(
            list(self.actor.parameters()) + list(self.critic.parameters()),
            lr=V.PPO["learning_rate"])
        self.roll = Rollout(n_steps, n_envs, n_act, n_stack, H, W)
        self.roll.set_dims(n_actor_obs, n_critic_obs)
        self.norm_a = RunningNorm(n_actor_obs)
        self.norm_c = RunningNorm(n_critic_obs)
        self.gamma = V.PPO["gamma"]
        self.lam = V.PPO["gae_lambda"]

    @torch.no_grad()
    def act(self, obs, deterministic=False):
        a = torch.as_tensor(self.norm_a(obs["actor"]), device=self.device).unsqueeze(0)
        c = torch.as_tensor(obs["camera"], device=self.device).unsqueeze(0)
        d = self.actor.dist(a, c)
        act = d.mean if deterministic else d.sample()
        val = self.critic(
            torch.as_tensor(self.norm_c(obs["critic"]), device=self.device).unsqueeze(0))
        return (act[0].cpu().numpy(),
                np.array([d.log_prob(act).sum(-1)[0].item()], dtype=np.float32),
                np.array([val[0].item()], dtype=np.float32))

    def store(self, t, obs, act, logp, val, rew, done):
        a = self.norm_a(obs["actor"])
        c = self.norm_c(obs["critic"])
        r = self.roll
        r.actor[t] = a
        r.critic[t] = c
        r.cam[t] = obs["camera"]
        r.act[t] = act
        r.logp[t] = logp
        r.val[t] = val
        r.rew[t] = rew
        r.done[t] = done

    def update(self, last_obs):
        r = self.roll
        with torch.no_grad():
            last_val = self.critic(
                torch.as_tensor(self.norm_c(last_obs["critic"]), device=self.device)
            ).cpu().numpy()

        adv = np.zeros_like(r.rew)
        last = np.zeros(r.n_envs, np.float32)
        for t in reversed(range(r.n_steps)):
            nv = last_val if t == r.n_steps - 1 else r.val[t + 1]
            nmask = 1.0 - r.done[t]
            delta = r.rew[t] + self.gamma * nv * nmask - r.val[t]
            last = delta + self.gamma * self.lam * nmask * last
            adv[t] = last
        ret = adv + r.val

        N = r.n_steps * r.n_envs
        A = torch.as_tensor(r.actor.reshape(N, -1), device=self.device)
        C = torch.as_tensor(r.critic.reshape(N, -1), device=self.device)
        I = torch.as_tensor(r.cam.reshape(N, *r.cam.shape[2:]), device=self.device)
        Ac = torch.as_tensor(r.act.reshape(N, -1), device=self.device)
        L = torch.as_tensor(r.logp.reshape(N), device=self.device)
        ADV = torch.as_tensor(adv.reshape(N), device=self.device)
        RET = torch.as_tensor(ret.reshape(N), device=self.device)
        ADV = (ADV - ADV.mean()) / (ADV.std() + 1e-8)

        n_mb = V.PPO["n_minibatches"]
        mb = N // n_mb
        stats = {"pg": 0.0, "vl": 0.0, "ent": 0.0, "kl": 0.0, "clip": 0.0, "n": 0}
        for _ in range(V.PPO["n_epochs"]):
            idx = torch.randperm(N, device=self.device)
            for k in range(n_mb):
                ii = idx[k * mb:(k + 1) * mb]
                d = self.actor.dist(A[ii], I[ii])
                logp = d.log_prob(Ac[ii]).sum(-1)
                ent = d.entropy().sum(-1).mean()
                ratio = (logp - L[ii]).exp()
                s1 = ratio * ADV[ii]
                s2 = torch.clamp(ratio, 1 - V.PPO["clip_range"],
                                 1 + V.PPO["clip_range"]) * ADV[ii]
                pg = -torch.min(s1, s2).mean()
                v = self.critic(C[ii])
                vl = F.mse_loss(v, RET[ii])
                loss = pg + V.PPO["value_loss_coef"] * vl - V.PPO["ent_coef"] * ent
                self.opt.zero_grad()
                loss.backward()
                torch.nn.utils.clip_grad_norm_(
                    list(self.actor.parameters()) + list(self.critic.parameters()),
                    V.PPO["max_grad_norm"])
                self.opt.step()
                with torch.no_grad():
                    kl = ((ratio - 1) - (logp - L[ii])).mean().item()
                    cf = ((ratio - 1).abs() > V.PPO["clip_range"]).float().mean().item()
                stats["pg"] += pg.item(); stats["vl"] += vl.item()
                stats["ent"] += ent.item(); stats["kl"] += kl
                stats["clip"] += cf; stats["n"] += 1
        for k in ("pg", "vl", "ent", "kl", "clip"):
            stats[k] /= max(stats["n"], 1)
        return stats

    def save(self, path):
        torch.save({"actor": self.actor.state_dict(),
                    "critic": self.critic.state_dict(),
                    "norm_a": (self.norm_a.mean, self.norm_a.var, self.norm_a.count),
                    "norm_c": (self.norm_c.mean, self.norm_c.var, self.norm_c.count)},
                   path)
