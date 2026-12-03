"""Independent recorded-episode reader. Fail on partial writes, labels or nonfinite arrays."""
import json
from pathlib import Path
import sys

import numpy as np
from PIL import Image

CAMERAS=("top","left_wrist","right_wrist")

def check(root,num,agent):
    episodes=[json.loads(s) for s in (root/"episodes.jsonl").read_text().splitlines()]
    assert len(episodes)==num and [r["episode"] for r in episodes]==list(range(num))
    assert len(list(root.glob("ep_*")))==num
    assert not list(root.glob("*.part")) and not list(root.glob(".*.part"))
    images=0; steps=0; chunks=0; norm=[]; losses=[]
    for r in episodes:
        ep=root/f"ep_{r['episode']:04d}"
        assert r==json.loads((ep/"episode.json").read_text())
        assert r["label"] in ("success","fail","abort"),r["label"]
        a,s,z=(np.load(ep/f"{n}.npy",allow_pickle=False) for n in ("actions","states","noise_z"))
        assert all(np.isfinite(x).all() for x in (a,s,z))
        assert a.shape==s.shape==(r["steps"],14)
        assert z.shape==(r["noise_chunks"],32) and len(z)==(r["chunks"] if agent else 0)
        assert np.all(np.abs(a)<=100) and np.all(a[:,[6,13]]>=0)
        ch=json.loads((ep/"chunks.json").read_text())
        assert len(ch)==r["chunks"]
        offset=0
        for i,c in enumerate(ch):
            assert c["start_step"]==offset and 1<=c["steps"]<=50 and c["index"]==i
            assert c["z_index"]==(i if agent else None)
            offset+=c["steps"]
        assert offset==len(a)
        if r["termination"]=="timeout": assert len(a)==750
        files=[ep/"start_top.png",*(ep/f"final_frame_{c}.png" for c in CAMERAS)]
        files += [ep/"obs_images"/f"{i:04d}_{c}.png" for i in range(len(ch)) for c in CAMERAS]
        assert len(list((ep/"obs_images").glob("*.png")))==3*len(ch)
        for p in files:
            with Image.open(p) as img:
                assert img.size==(640,480)
                img.verify()
        images+=len(files); steps+=len(a); chunks+=len(ch)
        norm.extend(np.linalg.norm(z,axis=1))
        losses.extend(r["losses"])
    if agent:
        assert norm and max(abs(np.asarray(norm)-32**.5))<1e-4
        assert losses and all(np.isfinite(x) for r in losses for x in r.values())
        assert (root/"sac.pt").is_file()
    else:
        assert not norm and not losses
    return dict(episodes=len(episodes),recorded_steps=steps,recorded_chunks=chunks,png_verified=images,
        noise_chunks=len(norm),noise_norm_range=[float(min(norm)),float(max(norm))] if norm else None,
        finite_updates=len(losses),errors=0)

def main():
    path=Path(sys.argv[1])
    result={"baseline":check(path/"baseline",40,False),"sac":check(path/"sac",150,True)}
    (path/"record_audit.json").write_text(json.dumps(result,indent=2)+"\n")
    print(json.dumps(result,indent=2))
if __name__=="__main__": main()
