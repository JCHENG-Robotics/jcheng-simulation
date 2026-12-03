"""Frozen 32 -> (50, 32) projection from scripts/dsrl/pi05_noise.py."""
import math

import torch

Z_DIM=32
CHUNK=50
NOISE_SEED=1234
RADIUS=math.sqrt(Z_DIM)

def unit_z(z):
    z=torch.as_tensor(z,dtype=torch.float32)
    norm=z.norm(dim=-1,keepdim=True)
    if z.shape[-1]!=Z_DIM or not torch.isfinite(z).all() or torch.any(norm<1e-8):
        raise ValueError("z must be finite nonzero 32-vectors")
    return z/(norm+1e-6)*RADIUS

class NoiseProjection:
    def __init__(self,device="cpu"):
        g=torch.Generator(device="cpu").manual_seed(NOISE_SEED)
        q,_=torch.linalg.qr(torch.randn(CHUNK*32,Z_DIM,generator=g,device="cpu",dtype=torch.float32))
        self.W=(q*math.sqrt(CHUNK*32/Z_DIM)).to(device)

    def __call__(self,z):
        z=unit_z(torch.as_tensor(z,device=self.W.device))
        return (z@self.W.T).reshape(*z.shape[:-1],CHUNK,32)
