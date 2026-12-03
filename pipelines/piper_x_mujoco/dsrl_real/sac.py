"""Vector-feature adaptation of scripts/dsrl/dsrl_sac.py (SAC + REDQ)."""
import math

import numpy as np
import torch
from torch import nn
from torch.nn import functional as F

from .noise import Z_DIM,unit_z

def mlp(i,o,h=256):
    return nn.Sequential(nn.Linear(i,h),nn.ReLU(),nn.Linear(h,h),nn.ReLU(),nn.Linear(h,o))

class Actor(nn.Module):
    def __init__(self,dim):
        super().__init__(); self.net=mlp(dim,2*Z_DIM)
    def forward(self,x,deterministic=False):
        mu,ls=self.net(x).chunk(2,dim=-1)
        if deterministic: return unit_z(mu.tanh()),None
        n=torch.distributions.Normal(mu,ls.clamp(-5,1).exp())
        u=n.rsample(); y=u.tanh()
        lp=(n.log_prob(u)-torch.log(1-y.square()+1e-6)).sum(-1)
        # Approximation: retain the reference squashed-Gaussian entropy
        # surrogate, but both Q training and environment see normalized z.
        return unit_z(y),lp

class Critic(nn.Module):
    def __init__(self,dim,heads=10):
        super().__init__()
        self.enc=nn.Sequential(nn.Linear(dim,128),nn.LayerNorm(128),nn.Tanh())
        self.heads=nn.ModuleList(mlp(128+Z_DIM,1,128) for _ in range(heads))
    def forward(self,x,z):
        p=torch.cat([self.enc(x),z],-1)
        return torch.cat([h(p) for h in self.heads],-1)

class Replay:
    def __init__(self,capacity,dim,seed):
        self.size=0; self.index=0; self.rng=np.random.default_rng(seed)
        self.capacity=capacity
        self.x=np.empty((capacity,dim),np.float32); self.x2=np.empty_like(self.x)
        self.z=np.empty((capacity,Z_DIM),np.float32)
        self.r=np.empty(capacity,np.float32); self.d=np.empty(capacity,np.float32)
    def add(self,x,z,r,x2,done):
        i=self.index
        self.x[i],self.z[i],self.r[i],self.x2[i],self.d[i]=x,z,r,x2,done
        self.index=(i+1)%self.capacity; self.size=min(self.size+1,self.capacity)
    def sample(self,num,device):
        ids=self.rng.integers(self.size,size=num)
        return tuple(torch.as_tensor(t[ids],device=device) for t in (self.x,self.z,self.r,self.x2,self.d))

class SAC:
    def __init__(self,feature_dim,device,seed=0,capacity=8192):
        self.device=device; self.dim=feature_dim; self.gamma=.97; self.tau=.005
        self.actor=Actor(feature_dim).to(device)
        self.critic=Critic(feature_dim).to(device)
        self.target=Critic(feature_dim).to(device).requires_grad_(False)
        self.target.load_state_dict(self.critic.state_dict())
        self.log_alpha=torch.tensor(math.log(.1),device=device,requires_grad=True)
        self.aopt=torch.optim.Adam(self.actor.parameters(),lr=3e-4)
        self.copt=torch.optim.Adam(self.critic.parameters(),lr=3e-4)
        self.topt=torch.optim.Adam([self.log_alpha],lr=3e-4)
        self.replay=Replay(capacity,feature_dim,seed)
        self.rng=np.random.default_rng(seed)
        self.updates=0

    @torch.no_grad()
    def choose(self,x,random=False,deterministic=False):
        if random: return unit_z(self.rng.standard_normal(Z_DIM).astype(np.float32)).numpy()
        xx=torch.as_tensor(x,dtype=torch.float32,device=self.device).reshape(1,self.dim)
        return self.actor(xx,deterministic)[0][0].cpu().numpy()

    def update(self,batch_size=64):
        x,z,r,x2,d=self.replay.sample(batch_size,self.device)
        alpha=self.log_alpha.detach().exp()
        with torch.no_grad():
            z2,lp2=self.actor(x2)
            j=torch.randperm(len(self.target.heads),device=self.device)[:2]
            q=self.target(x2,z2)[:,j].min(-1).values-alpha*lp2
            y=r+self.gamma*(1-d)*q
        v=self.critic(x,z)
        qc=F.mse_loss(v,y[:,None].expand_as(v))
        self.copt.zero_grad(set_to_none=True); qc.backward(); self.copt.step()
        self.critic.requires_grad_(False)
        try:
            za,lp=self.actor(x)
            ac=(alpha*lp-self.critic(x,za).mean(-1)).mean()
            self.aopt.zero_grad(set_to_none=True); ac.backward(); self.aopt.step()
        finally:
            self.critic.requires_grad_(True)
        ta=-(self.log_alpha*(lp.detach()-Z_DIM/2.)).mean()
        self.topt.zero_grad(set_to_none=True); ta.backward(); self.topt.step()
        with torch.no_grad():
            self.log_alpha.clamp_(-12,2)
            for dst,src in zip(self.target.parameters(),self.critic.parameters()):
                dst.lerp_(src,self.tau)
        stats=dict(critic_loss=float(qc.detach()),actor_loss=float(ac.detach()),
                   alpha_loss=float(ta.detach()),alpha=float(alpha))
        if not all(np.isfinite(v) for v in stats.values()): raise FloatingPointError(stats)
        self.updates+=1
        return stats

    def save(self,output):
        tmp=output.with_suffix(".pt.part")
        torch.save(dict(feature_dim=self.dim,actor=self.actor.state_dict(),critic=self.critic.state_dict(),
             target=self.target.state_dict(),actor_optimizer=self.aopt.state_dict(),critic_optimizer=self.copt.state_dict(),
             alpha_optimizer=self.topt.state_dict(),log_alpha=self.log_alpha.detach(),updates=self.updates,
             replay_count=self.replay.size),tmp)
        tmp.replace(output)
