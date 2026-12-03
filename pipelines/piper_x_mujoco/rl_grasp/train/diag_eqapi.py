# -*- coding: utf-8 -*-
"""MjsEquality 属性探测 + 修复方案验证"""
import os
import sys

import numpy as np

os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "config"))
import rl_config as C

spec = mujoco.MjSpec.from_file(C.SCENE)
eq = spec.equalities[0]
print("MjsEquality 属性:")
print(" ", [a for a in dir(eq) if not a.startswith("_")])
print("\n当前值:")
for a in ("type", "obj1", "obj2", "data", "solref", "solimp", "name"):
    print(f"  {a} = {getattr(eq, a, '<无>')}")
