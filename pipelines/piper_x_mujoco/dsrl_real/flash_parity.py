"""Compare FlashRT and LeRobot on a recorded frame. No robot, CAN or live camera."""
import argparse
import gc
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

MIN_COSINE = .999


def cosine_per_dimension(lerobot, flash):
    a, b = (np.asarray(x, dtype=np.float64) for x in (lerobot, flash))
    if any(x.shape != (50, 14) or not np.isfinite(x).all() for x in (a, b)):
        raise ValueError("Expected two finite 50 x 14 action chunks")
    denom = np.linalg.norm(a, axis=0) * np.linalg.norm(b, axis=0)
    cosines = np.full(14, np.nan)
    np.divide((a*b).sum(axis=0), denom, out=cosines, where=denom>0)
    return [float(np.clip(x,-1,1)) if np.isfinite(x) else None for x in cosines]


def passes(cosines):
    return len(cosines)==14 and all(x is not None and x>=MIN_COSINE for x in cosines)


def parity(flash_ckpt, lr_ckpt, obs, seed):
    from .backends import FlashRTBackend, LeRobotBackend, check_actions
    import torch

    # Explicitly quantize once to the FlashRT buffer dtype, then pass the exact
    # same values to LeRobot. Casting fp16 -> fp32 is lossless.
    raw=np.random.RandomState(seed).randn(50,32).astype(np.float16)
    lr=LeRobotBackend(lr_ckpt)
    reference=lr.predict([obs],raw_noise=raw.astype(np.float32)[None])[0]
    del lr
    gc.collect()
    torch.cuda.empty_cache()

    flash=FlashRTBackend(flash_ckpt)
    inp=flash.prepare(obs)
    flash.infer(inp,raw_noise=raw)  # warmup
    np.random.seed(seed)
    native=check_actions(flash.fe.infer(inp)["actions"]).copy()
    actual=check_actions(flash.infer(inp,raw_noise=raw)["actions"]).copy()
    prefix=flash.prefix_features().copy()
    override=check_actions(flash.infer(inp,np.arange(1,33,dtype=np.float32))["actions"])
    prefix_equal=bool(np.array_equal(prefix,flash.prefix_features()))
    default_equal=bool(np.array_equal(native.view(np.uint32),actual.view(np.uint32)))
    override_changed=bool(not np.array_equal(actual,override))
    cosines=cosine_per_dimension(reference,actual)
    return dict(
        dimensions=flash.dimensions, flash_frontend=type(flash.fe).__name__,
        shape=list(actual.shape), noise_shape=list(raw.shape),
        fp16_noise_sha256=hashlib.sha256(raw.tobytes()).hexdigest(),
        default_equal=default_equal, override_changed=override_changed, prefix_equal=prefix_equal,
        prefix_shape=list(prefix.shape), threshold=MIN_COSINE, cosines=cosines,
        mean_abs_error_by_dim=np.abs(reference-actual).mean(axis=0).tolist(),
        max_abs=float(np.abs(reference-actual).max()), cosine_pass=passes(cosines),
        passed=passes(cosines) and default_equal and prefix_equal and override_changed,
    )


def main():
    sys.dont_write_bytecode=True
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--ckpt",type=Path,required=True,help="FlashRT-format weights")
    p.add_argument("--lerobot-ckpt",type=Path,help="Matching LeRobot-format weights")
    p.add_argument("--data",type=Path)
    p.add_argument("--episode",type=int,default=0)
    p.add_argument("--frame",type=int,default=0)
    p.add_argument("--seed",type=int,default=1234)
    p.add_argument("--config-only",action="store_true",help="Read config without importing FlashRT")
    a=p.parse_args()
    from .backends import FLASHRT_COMMIT, flash_dimensions
    from .robots import PIPER_KEYS

    dims=flash_dimensions(a.ckpt)
    if a.config_only:
        print(json.dumps(dict(**dims,hardware_connected=False)))
        return
    if a.lerobot_ckpt is None or a.data is None:
        p.error("--lerobot-ckpt and --data are required for the same-noise comparison")
    if a.ckpt.resolve()==a.lerobot_ckpt.resolve() or flash_dimensions(a.lerobot_ckpt)!=dims:
        p.error("Expected separate, matching FlashRT and LeRobot exports")
    from .data import DemoData

    obs=DemoData(a.data).observation(a.episode,a.frame)
    result=parity(a.ckpt,a.lerobot_ckpt,obs,a.seed)
    by_dim=dict(zip(PIPER_KEYS,result.pop("cosines")))
    print(json.dumps(dict(**result,cosine_by_dim=by_dim,
        failed_dimensions=[k for k,v in by_dim.items() if v is None or v<MIN_COSINE],
        expected_flashrt_commit=FLASHRT_COMMIT, episode=a.episode, frame=a.frame, seed=a.seed,
        hardware_connected=False),indent=2,allow_nan=False))
    if not result["passed"]:
        raise SystemExit(1)


if __name__=="__main__":
    main()
