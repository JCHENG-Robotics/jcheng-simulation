"""Append-free per-episode files then atomically publish the episode index row."""
from dataclasses import asdict
import json
import os
from pathlib import Path

import numpy as np
from PIL import Image

CAMS=("top","left_wrist","right_wrist")

class EpisodeRecorder:
    def __init__(self,out,episode,pos,start):
        self.out=Path(out); self.ep=episode; self.pos=pos
        self.final=self.out/f"ep_{episode:04d}"
        if self.final.exists(): raise FileExistsError(self.final)
        self.temp=self.out/f".ep_{episode:04d}.part"
        self.temp.mkdir()
        (self.temp/"obs_images").mkdir()
        self.states=[]; self.actions=[]; self.z=[]; self.chunks=[]
        self.save_png(self.temp/"start_top.png",start["images"]["top"])

    @staticmethod
    def save_png(path,img):
        Image.fromarray(np.asarray(img,dtype=np.uint8)).save(path,compress_level=1)

    def chunk(self,obs,z):
        j=len(self.chunks)
        for camera in CAMS:
            self.save_png(self.temp/"obs_images"/f"{j:04d}_{camera}.png",obs["images"][camera])
        idx=None
        if z is not None:
            idx=len(self.z); self.z.append(np.asarray(z,dtype=np.float32).copy())
        self.chunks.append(dict(index=j,start_step=len(self.actions),steps=0,z_index=idx))

    def step(self,state,action):
        self.states.append(np.asarray(state,dtype=np.float32).copy())
        self.actions.append(np.asarray(action,dtype=np.float32).copy())
        self.chunks[-1]["steps"]+=1

    def finish(self,obs,**row):
        for c in CAMS:
            self.save_png(self.temp/f"final_frame_{c}.png",obs["images"][c])
        for n,a,shape in (("states",self.states,14),("actions",self.actions,14),("noise_z",self.z,32)):
            np.save(self.temp/f"{n}.npy",np.array(a,dtype=np.float32).reshape(-1,shape),allow_pickle=False)
        (self.temp/"chunks.json").write_text(json.dumps(self.chunks,indent=2)+"\n")
        rec=dict(episode=self.ep,placement=asdict(self.pos),steps=len(self.actions),
                 chunks=len(self.chunks),noise_chunks=len(self.z),**row)
        line=json.dumps(rec,ensure_ascii=False,allow_nan=False)+"\n"
        (self.temp/"episode.json").write_text(line)
        self.temp.rename(self.final)
        with open(self.out/"episodes.jsonl","a",encoding="utf8") as f:
            f.write(line); f.flush(); os.fsync(f.fileno())
        return rec
