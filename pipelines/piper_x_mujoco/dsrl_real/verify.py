"""Run deterministic noise equivalence, paired statistics and single-chunk timing."""
import argparse
import json
from pathlib import Path
import sys
import time

import numpy as np

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--data",type=Path,required=True); p.add_argument("--ckpt",type=Path,required=True)
    p.add_argument("--out",type=Path,required=True); a=p.parse_args()
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
    from pi05_offline_check import safe_runtime
    from eval_pi05_kit import require_idle_gpu
    safe_runtime(a.out.resolve()); require_idle_gpu()
    import torch
    from .backends import LeRobotBackend
    from .data import DemoData
    from .noise import unit_z
    b=LeRobotBackend(a.ckpt)
    print("LOADED",b.load_info,flush=True)
    ds=DemoData(a.data)
    samples=[(ep,int((len(ds.episodes[ep][0])-1)*fraction)) for ep in (0,22,42,66,99)
             for fraction in (0,.33,.55,.84)]
    obs=[ds.observation(e,t) for e,t in samples]
    eq=[]
    for (e,t),o in zip(samples,obs):
        seed=7823+e*10000+t
        torch.manual_seed(seed)
        y=b.predict([o])
        torch.manual_seed(seed)
        raw=b.policy.model.sample_noise((1,50,32),b.device)
        y2=b.predict([o],raw_noise=raw)
        eq.append(dict(episode=e,frame=t,bit_equal=bool(np.array_equal(y.view(np.uint32),y2.view(np.uint32))),
                       max_abs_pct=float(np.max(np.abs(y-y2)))))
    print("BITWISE",sum(x["bit_equal"] for x in eq),"/",len(eq),flush=True)
    zall=[]; default=[]; projected=[]
    for i,o in enumerate(obs):
        torch.manual_seed(87000+i)
        default.append(b.predict([o]*8))
        z=torch.randn(8,32,generator=torch.Generator().manual_seed(89000+i))
        zall.append(unit_z(z).numpy())
        projected.append(b.predict([o]*8,raw_noise=b.project(z)))
    d=np.array(default); q=np.array(projected)
    # 20 observations x 8 samples x 50 time steps x 14 channels.
    def compare(d,q):
        denom=float(np.abs(d).mean())
        return dict(default_mean_abs_pct=denom,projected_mean_abs_pct=float(np.abs(q).mean()),
            relative_amplitude_change_pct=float(100*(np.abs(q).mean()-denom)/max(denom,1e-9)),
            mean_chunk_shift_pct_points=float(np.abs(q.mean(axis=1)-d.mean(axis=1)).mean()),
            mean_chunk_shift_pct_of_default_amplitude=float(100*np.abs(q.mean(axis=1)-d.mean(axis=1)).mean()/max(denom,1e-9)),
            default_temporal_delta_pct=float(np.abs(np.diff(d,axis=2)).mean()),
            projected_temporal_delta_pct=float(np.abs(np.diff(q,axis=2)).mean()),
            default_per_channel_mean_pct=d.mean(axis=(0,1,2)).tolist(),projected_per_channel_mean_pct=q.mean(axis=(0,1,2)).tolist())
    milliseconds=[]
    for o in obs:
        start=time.perf_counter(); b.act(o); torch.cuda.synchronize()
        milliseconds.append((time.perf_counter()-start)*1000)
    result=dict(model=b.load_info,samples=samples,bitwise=eq,bitwise_count=sum(x["bit_equal"] for x in eq),
        default_vs_projected=compare(d,q),working_right_arm=compare(d[...,:7],q[...,:7]),
        z_norm_range=list(map(float,[np.linalg.norm(zall,axis=-1).min(),np.linalg.norm(zall,axis=-1).max()])),
        infer_ms=dict(median=float(np.median(milliseconds)),p95=float(np.percentile(milliseconds,95)),
                      min=min(milliseconds),max=max(milliseconds),samples=milliseconds))
    (a.out/"noise_metrics.json").write_text(json.dumps(result,ensure_ascii=False,indent=2)+"\n")
    np.savez_compressed(a.out/"noise_actions.npz",default=d,projected=q,z=zall)
    print(json.dumps(result,ensure_ascii=False),flush=True)
if __name__=="__main__": main()
