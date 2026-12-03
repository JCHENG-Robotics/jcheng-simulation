# -*- coding: utf-8 -*-
"""验证材质是否生效: 用不同灰度渲染, 看像素是否随之变化。"""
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

W, H = 640, 400
for gray in (0.62, 0.35, 0.15):
    spec = mujoco.MjSpec.from_file(C.SCENE)
    for mat in spec.materials:
        if mat.name == "table_mat":
            mat.rgba = np.array([gray, gray, gray, 1.0])
    m = spec.compile()
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    r = mujoco.Renderer(m, H, W)
    r.update_scene(d, camera=m.camera("main_cam").id)
    img = r.render()
    r.close()
    # 桌面中心区(画面中央) + 左下方
    c1 = img[int(H*0.55):int(H*0.65), int(W*0.45):int(W*0.55)]
    c2 = img[int(H*0.80):int(H*0.88), int(W*0.20):int(W*0.35)]
    print(f"  材质 {gray:.2f} -> 画面中央 {np.round(c1.reshape(-1,3).mean(0),0)}"
          f"   左下方 {np.round(c2.reshape(-1,3).mean(0),0)}")
