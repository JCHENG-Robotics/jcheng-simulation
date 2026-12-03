"""CPU-only tests of FlashRT config gating, raw-noise injection and the cosine gate."""
from pathlib import Path
import argparse
import ast
import hashlib
import json
import textwrap
from unittest.mock import patch

import numpy as np
import torch

from .backends import FlashRTBackend, FLASHRT_INFER_AST, flash_dimensions
from .flash_parity import cosine_per_dimension, passes


class OfflineFrontend:
    def __init__(self, *, action_horizon, robot_action_dim, state_prompt_dim,
                 capture_prefix, state_prompt_mode, state_prompt_fixed_max_len):
        self.Sa=action_horizon
        self._robot_action_dim=robot_action_dim
        self._state_prompt_dim=state_prompt_dim
        self._rl_config=None
        self.capture_prefix=capture_prefix
        self._state_prompt_mode=state_prompt_mode
        self._state_prompt_fixed_max_len=state_prompt_fixed_max_len
        self.norm_stats={k:dict(q01=np.zeros(14),q99=np.ones(14)) for k in ("state","actions")}
        self._prefix_probe=torch.tensor([[1.,2.],[3.,4.],[999.,999.]])

    @property
    def last_prefix_valid(self):
        return self._prefix_probe[:2]

    def infer(self, obs, debug=False):
        R_np = np.random.randn(self.Sa,32).astype(np.float16)
        return {"actions":R_np[:,:self._robot_action_dim]}


def must_reject(call):
    try:
        call()
    except ValueError:
        return
    raise AssertionError("Bad FlashRT state passed")


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--config",type=Path,required=True)
    p.add_argument("--source",type=Path,required=True)
    p.add_argument("--out",type=Path,required=True)
    a=p.parse_args()
    a.out.mkdir(parents=True,exist_ok=False)
    (a.out/"config.json").write_bytes(a.config.read_bytes())
    cfg=json.loads(a.config.read_text())
    dims=flash_dimensions(a.out)
    assert dims==dict(action_horizon=50,robot_action_dim=14,state_prompt_dim=14)

    src=ast.parse(textwrap.dedent(a.source.read_text()))
    frontend=next(x for x in src.body if isinstance(x,ast.ClassDef) and x.name=="Pi05TorchFrontendThor")
    infer=next(x for x in frontend.body if isinstance(x,ast.FunctionDef) and x.name=="infer")
    fingerprint=hashlib.sha256(ast.dump(infer).encode()).hexdigest()
    assert fingerprint==FLASHRT_INFER_AST,(fingerprint,FLASHRT_INFER_AST)

    fe=OfflineFrontend(**dims,capture_prefix=True,state_prompt_mode="fixed",state_prompt_fixed_max_len=200)
    backend=FlashRTBackend(a.out,frontend=fe,check_pin=False)
    raw=np.random.RandomState(10).randn(50,32).astype(np.float16)
    assert np.array_equal(backend.infer({},raw_noise=raw)["actions"],raw[:,:14])
    np.random.seed(10)
    assert np.array_equal(backend.infer({})["actions"],raw[:,:14])
    assert np.array_equal(backend.prefix_features(),[2,3])
    must_reject(lambda: backend.infer({},raw_noise=np.zeros((50,14))))
    good=raw[:,:14].astype(np.float32)
    assert passes(cosine_per_dimension(good,good))
    bad=good.copy(); bad[:,6]*=-1
    assert not passes(cosine_per_dimension(good,bad))
    bad[:,6]=0
    assert not passes(cosine_per_dimension(good,bad))

    fe._state_prompt_dim=32
    must_reject(lambda: FlashRTBackend(a.out,frontend=fe,check_pin=False))
    fe._state_prompt_dim=14
    fe.norm_stats["state"]["q01"]=np.zeros(32)
    must_reject(lambda: FlashRTBackend(a.out,frontend=fe,check_pin=False))
    with patch("dsrl_real.backends._wrap_infer") as spy:
        for bad in ({}, {**cfg,"chunk_size":10}, {**cfg,"state_prompt_dim":32},
                    {**cfg,"action_feature_names":cfg["action_feature_names"][:-1]}):
            (a.out/"config.json").write_text(json.dumps(bad))
            must_reject(lambda: FlashRTBackend(a.out,frontend=fe))
        (a.out/"config.json").unlink()
        must_reject(lambda: FlashRTBackend(a.out,frontend=fe))
        spy.assert_not_called()
    result=dict(dimensions=dims,config_negative_cases=5,actual_frontend_source_pin=fingerprint,
                same_raw_noise=True,masked_prefix_mean=True,cosine_negative_cases=2,errors=0)
    (a.out/"result.json").write_text(json.dumps(result,indent=2)+"\n")
    print(json.dumps(result))


if __name__=="__main__":
    main()
