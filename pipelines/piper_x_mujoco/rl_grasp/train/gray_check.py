# -*- coding: utf-8 -*-
"""量桌面区域的实际像素值, 判断灰到什么程度。"""
import os
import sys

import numpy as np

os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "config"))
import rl_config as C  # noqa

m = mujoco.MjModel.from_xml_path(C.SCENE)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)

gid = [g for g in range(m.ngeom) if m.geom_bodyid[g] == m.body("target").id][0]
print(f"物块 rgba(材质外) = {np.round(m.geom_rgba[gid],3)}")
print(f"材质 table_mat rgba = "
      f"{np.round(m.mat_rgba[m.mat('table_mat').id],3)}")
print(f"材质 target_obj rgba = "
      f"{np.round(m.mat_rgba[m.mat('target_obj').id],3)}")

W, H = 640, 400
cid = m.camera("main_cam").id
r = mujoco.Renderer(m, H, W)
r.update_scene(d, camera=cid)
img = r.render()
r.close()

# 采样: 桌面区域(画面中下部) vs 物块附近
table_patch = img[int(H * 0.75):int(H * 0.85), int(W * 0.15):int(W * 0.30)]
print(f"\n桌面采样区均值 = {np.round(table_patch.reshape(-1,3).mean(0),1)} (0-255)")
print(f"整图均值       = {np.round(img.reshape(-1,3).mean(0),1)}")
