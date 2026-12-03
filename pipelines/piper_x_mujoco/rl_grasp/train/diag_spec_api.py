import os
import sys

import mujoco

sys.path.insert(0, "/home/ums-5090/rjx/piper_x/rl_grasp")
sys.path.insert(0, "/home/ums-5090/rjx/piper_x/rl_grasp/config")
import rl_config as C

spec = mujoco.MjSpec.from_file(C.SCENE)
g = spec.geoms[0]
print("geom attrs:", [a for a in dir(g) if not a.startswith("_")][:40])
print()
print("type:", type(g))
for name in ("parent", "body", "meshname", "mesh_name", "type", "size"):
    print(f"  {name}: {getattr(g, name, '<无>')}")
print()
n = 0
for g in spec.geoms:
    p = getattr(g, "parent", None)
    bname = p.name if p is not None else "?"
    if bname in ("gripper_link1", "gripper_link2"):
        print(f"  垫片: body={bname} type={g.type} size={g.size} mesh={getattr(g,'meshname','?')}")
        n += 1
print("找到", n)
