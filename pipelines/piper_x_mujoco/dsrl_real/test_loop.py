"""Use a real stdin pipe and real pseudo-terminal; verify recorded bytes and tray geometry."""
from pathlib import Path
import argparse
import io
import json
import os
import pty
import subprocess
import sys
import termios
import time

import numpy as np
from PIL import Image

from .keys import KeyReader
from .placement import Placement,clear_of_tray
from .grasp import GraspDetector

def validate(path,want):
    episodes=[json.loads(s) for s in (path/"episodes.jsonl").read_text().splitlines()]
    assert [(e["label_key"],e["label_source"]) for e in episodes]==want,episodes
    for r in episodes:
        ep=path/f"ep_{r['episode']:04d}"
        assert r==json.loads((ep/"episode.json").read_text())
        states=np.load(ep/"states.npy",allow_pickle=False)
        a=np.load(ep/"actions.npy",allow_pickle=False)
        z=np.load(ep/"noise_z.npy",allow_pickle=False)
        ch=json.loads((ep/"chunks.json").read_text())
        assert a.shape==states.shape==(r["steps"],14) and len(a)>0
        assert len(ch)==r["chunks"] and sum(x["steps"] for x in ch)==len(a)
        assert z.shape==(r["noise_chunks"],32)
        assert np.isfinite(a).all() and np.isfinite(states).all() and np.isfinite(z).all()
        images=sorted((ep/"obs_images").glob("*.png"))
        assert len(images)==3*len(ch)
        for img in [ep/"start_top.png",*ep.glob("final_frame_*.png"),*images]:
            with Image.open(img) as f: f.verify()
    assert len(list(path.glob("ep_*")))==len(episodes) and not list(path.glob("*.part"))
    return episodes

def simulate_input(a,name,keys,want,timeout):
    dest=a.out/name
    cmd=[sys.executable,"-m","dsrl_real.loop","--robot","fake","--backend","fake","--labeler","keys",
         "--placement",str(a.placement),"--data",str(a.data),"--out",str(dest),"--episodes","8","--timeout",str(timeout)]
    with subprocess.Popen(cmd,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.STDOUT) as pr:
        assert pr.stdin
        pr.stdin.write(keys); pr.stdin.flush()
        txt,_=pr.communicate(timeout=12)
        (a.out/f"{name}.log").write_bytes(txt)
        if pr.returncode: raise RuntimeError(txt.decode())
        assert txt.count(b"RUNNING")==len(want)==txt.count(b"DONE"),txt.decode()
    rows=validate(dest/"baseline",want)
    return [e["steps"] for e in rows]

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--data",type=Path,required=True);p.add_argument("--placement",type=Path,required=True)
    p.add_argument("--out",type=Path,required=True);a=p.parse_args()
    a.out.mkdir(exist_ok=False,parents=True)
    master,slave=pty.openpty()
    try:
        saved=termios.tcgetattr(slave)
        try:
            with KeyReader(slave) as k:
                assert termios.tcgetattr(slave)!=saved
                os.write(master,b"s")
                assert k.read(.5)=="s"
                raise KeyboardInterrupt
        except KeyboardInterrupt:
            assert termios.tcgetattr(slave)==saved
    finally:
        os.close(master);os.close(slave)
    p=Placement(a.placement)
    samples=[next(p) for _ in range(300)]
    assert {s.cell for s in samples}==set(range(1,10))
    assert all(clear_of_tray(s.xy,s.yaw_deg) for s in samples)
    fp=Placement(a.placement,fixed=True)
    turns=[next(fp).point for _ in range(8)]
    assert turns==[f"P{i}" for i in (1,2,3,4,5,6,1,2)]
    g=GraspDetector(56,59)
    assert g.update(0,57,.41,1/30)==(False,False)
    checks=[g.update(0,57,.45,1/30) for _ in range(10)]
    assert not any(t[0] for t in checks[:8]) and checks[8][0] and not checks[9][0]
    assert g.update(0,0,.45,1/30)[1] and not g.update(0,0,.45,1/30)[1]
    steps=simulate_input(a,"pipe_keys",b" S F XQ",[("s","keys"),("f","keys"),("x","keys")],3)
    timeout_steps=simulate_input(a,"pipe_timeout",b" ",[("f","timeout")],.25)
    result=dict(pipe_labels="S F X and Q on next ready state",n_key_episodes=3,key_steps=steps,
        timeout="F",timeout_steps=timeout_steps,tty_restored_on_interrupt=True,
        placement_samples=300,covered_cells=9,fixed_cycle=turns,grasp_detector=True,errors=0)
    (a.out/"fake_checks.json").write_text(json.dumps(result,indent=2)+"\n")
    print(result)
if __name__=="__main__": main()
