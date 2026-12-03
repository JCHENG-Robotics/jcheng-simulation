"""Seeded nine-cell training positions and cyclic, measured evaluation positions."""
from dataclasses import dataclass
import json
from pathlib import Path

import numpy as np

def clear_of_tray(xy,yaw_deg,margin=.005):
    # Separating-axis test for the oriented box vs expanded axis-aligned tray.
    q=np.radians(yaw_deg); c,s=np.cos(q),np.sin(q)
    u=np.array([c,s]); v=np.array([-s,c]); d=np.array(xy)-[.9885,.0335]
    tray=np.array([.0675+margin,.0465+margin])
    for a in (np.array([1.,0.]),np.array([0.,1.]),u,v):
        if abs(d@a)>=np.abs(a)@tray+.062*abs(u@a)+.041*abs(v@a): return True
    return False

@dataclass(frozen=True)
class Position:
    cell: int
    xy: tuple
    yaw_deg: float
    point: str | None = None
    @property
    def B_cm(self): return 100*(1.30-self.xy[0])
    @property
    def C_cm(self): return 100*(.43-self.xy[1])

class Placement:
    def __init__(self,path,seed=0,fixed=False):
        self.clear=clear_of_tray
        self.raw=json.loads(Path(path).read_text())
        self.lo,self.hi=np.array(self.raw["bounds_xy"],dtype=float)
        self.rng=np.random.default_rng(seed)
        self.fixed=fixed
        self.i=0
        self.step=(self.hi-self.lo)/3
        self.observed=np.array([r["yaw_deg"] for r in self.raw["poses"]])
        if len(self.raw["evaluation"])!=6 or not np.all(self.step>0):
            raise ValueError("Invalid placement sheet")

    def __next__(self):
        if self.fixed:
            r=self.raw["evaluation"][self.i%6]
            self.i+=1
            xy=np.array(r["xy"]); q=float(r["yaw_deg"])
            col,row=np.clip((xy-self.lo)/self.step,0,2).astype(int)
            if not self.clear(xy,q): raise ValueError("Fixed pose touches tray")
            return Position(int(1+col+3*row),tuple(map(float,xy)),q,r["point"])
        cell=int(self.rng.integers(9))
        col,row=cell%3,cell//3
        c=self.lo+self.step*[col,row]
        for _ in range(2000):
            xy=self.rng.uniform(c,c+self.step); q=float(self.rng.choice(self.observed))
            if self.clear(xy,q):
                return Position(cell+1,tuple(map(float,xy)),q)
        raise RuntimeError(f"Could not sample a tray-clear pose in cell {cell+1}")
