"""Unit tests for the exact projection and the FlashRT staging buffer."""
import unittest
import numpy as np
import torch
from .backends import FlashRTBackend
from .noise import NoiseProjection,unit_z

class FakeTorchFrontend:
    Sa=50
    _rl_config=None
    def __init__(self):
        self._g_noise=np.empty((self.Sa,32),dtype=np.float16)
        self.n_calls=0
    def infer(self,observation,debug=False):
        R_np = np.random.randn(self.Sa,32).astype(np.float16)
        np.copyto(self._g_noise.reshape(-1,32),R_np)
        self.n_calls+=1
        return {"actions":self._g_noise[:, :14].copy()}

class NoiseTests(unittest.TestCase):
    def test_exact_seed_and_radius(self):
        v=torch.arange(1,33,dtype=torch.float32)
        g=torch.Generator().manual_seed(1234)
        q,_=torch.linalg.qr(torch.randn(1600,32,generator=g))
        original=(v/(v.norm()+1e-6)*32**.5)@(q*50**.5).T
        torch.testing.assert_close(NoiseProjection()(v),original.reshape(50,32),rtol=0,atol=0)
        torch.testing.assert_close(unit_z(v).norm(),torch.tensor(32**.5))
        torch.testing.assert_close(NoiseProjection()(v).norm(),torch.tensor(40.))

    def test_default_and_injected(self):
        b=FlashRTBackend(frontend=FakeTorchFrontend(),check_pin=False)
        np.random.seed(61)
        original=b.fe.infer({})
        np.random.seed(61)
        np.testing.assert_array_equal(b.infer({})["actions"],original["actions"])
        v=np.arange(1,33,dtype=np.float32)
        np.random.seed(23)
        b.infer({},v)
        np.testing.assert_array_equal(b.fe._g_noise,b.project(v).numpy().astype(np.float16))
        self.assertEqual(b.fe._g_noise.shape,(50,32))
        self.assertEqual(b.fe._g_noise.dtype,np.float16)
        after=np.random.randn(2)
        np.random.seed(23)
        np.testing.assert_array_equal(after,np.random.randn(2))
        self.assertEqual(b.fe.n_calls,3)
