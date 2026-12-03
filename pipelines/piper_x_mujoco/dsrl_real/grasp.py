"""Dwell-based grasp signal from closure command, measured opening and FK lift."""
from dataclasses import dataclass
import math

@dataclass
class GraspDetector:
    minimum_pct: float
    maximum_pct: float
    dwell_s: float=.30
    close_below_pct: float=20.
    lift_above_m: float=.03
    drop_below_pct: float=5.
    def reset(self):
        self.base_z=None
        self.streak=0.
        self.grasped=False
        self._drop_warned=False
    def __post_init__(self):
        if not 0<self.minimum_pct<=self.maximum_pct<=100: raise ValueError("Invalid gripper thresholds")
        self.reset()
    def update(self,command,actual,z,dt):
        if not all(map(math.isfinite,(command,actual,z,dt))): raise ValueError("Nonfinite grasp input")
        if command>=self.close_below_pct:
            self.base_z=None; self.streak=0.
            return False,False
        if self.base_z is None: self.base_z=z
        condition=(self.minimum_pct<=actual<=self.maximum_pct and z-self.base_z>self.lift_above_m)
        self.streak=self.streak+dt if condition else 0.
        grasp=(not self.grasped and self.streak+1e-9>=self.dwell_s)
        if grasp: self.grasped=True
        drop=self.grasped and actual<self.drop_below_pct and not self._drop_warned
        if drop: self._drop_warned=True
        return grasp,drop
